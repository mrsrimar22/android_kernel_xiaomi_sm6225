// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal msm_performance driver for QTI perf HAL.
 * Exposes the legacy /sys/module/msm_performance sysfs ABI using only
 * standard APIs available in this 4.19 tree.
 */

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/sched/core_ctl.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define POLL_INT		25

struct cpu_limit {
	unsigned int min;
	unsigned int max;
};

static DEFINE_PER_CPU(struct cpu_limit, perf_limits);

static int parse_one_pair(char *token, unsigned int *cpu, unsigned int *freq)
{
	char *sep;

	sep = strchr(token, ':');
	if (!sep)
		return -EINVAL;

	*sep++ = '\0';
	if (kstrtouint(token, 10, cpu) || kstrtouint(sep, 10, freq))
		return -EINVAL;
	if (*cpu >= nr_cpu_ids || !cpu_possible(*cpu))
		return -EINVAL;

	return 0;
}

static int parse_freq_pairs(const char *buf, bool is_max,
			    struct cpumask *mask)
{
	char *tmp, *cursor, *token;
	unsigned int cpu, freq;
	int ret = 0;

	/* First pass: validate all tokens before updating perf_limits. */
	tmp = kstrdup(buf, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	cursor = tmp;
	while ((token = strsep(&cursor, " \t\n")) != NULL) {
		if (!*token)
			continue;
		ret = parse_one_pair(token, &cpu, &freq);
		if (ret) {
			kfree(tmp);
			return ret;
		}
	}
	kfree(tmp);

	/* Second pass: apply validated limits and mark affected CPUs. */
	tmp = kstrdup(buf, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	cursor = tmp;
	while ((token = strsep(&cursor, " \t\n")) != NULL) {
		if (!*token)
			continue;
		ret = parse_one_pair(token, &cpu, &freq);
		if (ret)
			break;
		if (is_max)
			WRITE_ONCE(per_cpu(perf_limits, cpu).max, freq);
		else
			WRITE_ONCE(per_cpu(perf_limits, cpu).min, freq);
		cpumask_set_cpu(cpu, mask);
	}

	kfree(tmp);
	return ret;
}

static void update_affected_policies(cpumask_var_t mask)
{
	struct cpufreq_policy policy;
	unsigned int cpu, sibling;

	get_online_cpus();
	for_each_cpu(cpu, mask) {
		if (cpufreq_get_policy(&policy, cpu))
			continue;
		if (cpu_online(cpu))
			cpufreq_update_policy(cpu);
		for_each_cpu(sibling, policy.related_cpus)
			cpumask_clear_cpu(sibling, mask);
	}
	put_online_cpus();
}

static int set_cpu_freq_limit(const char *val, bool is_max)
{
	cpumask_var_t mask;
	int ret;

	if (!alloc_cpumask_var(&mask, GFP_KERNEL))
		return -ENOMEM;

	cpumask_clear(mask);
	ret = parse_freq_pairs(val, is_max, mask);
	if (!ret)
		update_affected_policies(mask);

	free_cpumask_var(mask);
	return ret;
}

static int get_cpu_freq_limit(char *buf, bool is_max)
{
	unsigned int cpu, val;
	int len = 0;

	for_each_present_cpu(cpu) {
		if (len >= PAGE_SIZE - 1)
			break;
		val = is_max ? READ_ONCE(per_cpu(perf_limits, cpu).max) :
			       READ_ONCE(per_cpu(perf_limits, cpu).min);
		len += scnprintf(buf + len, PAGE_SIZE - len, "%u:%u ",
				 cpu, val);
	}
	if (len < PAGE_SIZE - 1)
		len += scnprintf(buf + len, PAGE_SIZE - len, "\n");
	return len;
}

static int set_cpu_min_freq(const char *val, const struct kernel_param *kp)
{
	return set_cpu_freq_limit(val, false);
}

static int get_cpu_min_freq(char *buf, const struct kernel_param *kp)
{
	return get_cpu_freq_limit(buf, false);
}

static const struct kernel_param_ops param_ops_cpu_min_freq = {
	.set = set_cpu_min_freq,
	.get = get_cpu_min_freq,
};
module_param_cb(cpu_min_freq, &param_ops_cpu_min_freq, NULL, 0644);

static int set_cpu_max_freq(const char *val, const struct kernel_param *kp)
{
	return set_cpu_freq_limit(val, true);
}

static int get_cpu_max_freq(char *buf, const struct kernel_param *kp)
{
	return get_cpu_freq_limit(buf, true);
}

static const struct kernel_param_ops param_ops_cpu_max_freq = {
	.set = set_cpu_max_freq,
	.get = get_cpu_max_freq,
};
module_param_cb(cpu_max_freq, &param_ops_cpu_max_freq, NULL, 0644);

static int perf_adjust_notify(struct notifier_block *nb,
			      unsigned long val, void *data)
{
	struct cpufreq_policy *policy = data;
	struct cpu_limit *lim;

	if (val != CPUFREQ_ADJUST)
		return NOTIFY_OK;

	lim = &per_cpu(perf_limits, policy->cpu);
	cpufreq_verify_within_limits(policy, READ_ONCE(lim->min),
				     READ_ONCE(lim->max));
	return NOTIFY_OK;
}

static struct notifier_block perf_cpufreq_nb = {
	.notifier_call = perf_adjust_notify,
};

static DEFINE_SPINLOCK(notif_lock);
static unsigned int notif_nrb, notif_tld, notif_count;
static unsigned int notif_top_ld[MAX_CLUSTERS], notif_curr_cp[MAX_CLUSTERS];
static unsigned int notif_aggr_big_nr, notif_aggr_top_load;
static unsigned int notif_top_load[MAX_CLUSTERS], notif_curr_cap[MAX_CLUSTERS];
static struct kobject *notify_kobj;

static void nr_notify_userspace(struct work_struct *work)
{
	if (!notify_kobj)
		return;

	sysfs_notify(notify_kobj, NULL, "aggr_top_load");
	sysfs_notify(notify_kobj, NULL, "aggr_big_nr");
	sysfs_notify(notify_kobj, NULL, "top_load_cluster");
	sysfs_notify(notify_kobj, NULL, "curr_cap_cluster");
}

static DECLARE_WORK(sysfs_notify_work, nr_notify_userspace);

static int msm_perf_core_ctl_notify(struct notifier_block *nb,
				    unsigned long unused, void *data)
{
	struct core_ctl_notif_data *d = data;
	unsigned long flags;
	int cluster;

	spin_lock_irqsave(&notif_lock, flags);
	notif_nrb += d->nr_big;
	notif_tld += d->coloc_load_pct;
	for (cluster = 0; cluster < MAX_CLUSTERS; cluster++) {
		notif_top_ld[cluster] += d->ta_util_pct[cluster];
		notif_curr_cp[cluster] += d->cur_cap_pct[cluster];
	}
	if (++notif_count == POLL_INT) {
		notif_aggr_big_nr = DIV_ROUND_UP(notif_nrb, POLL_INT);
		notif_aggr_top_load = notif_tld / POLL_INT;
		for (cluster = 0; cluster < MAX_CLUSTERS; cluster++) {
			notif_top_load[cluster] = notif_top_ld[cluster] / POLL_INT;
			notif_curr_cap[cluster] = notif_curr_cp[cluster] / POLL_INT;
			notif_top_ld[cluster] = 0;
			notif_curr_cp[cluster] = 0;
		}
		notif_nrb = 0;
		notif_tld = 0;
		notif_count = 0;
		spin_unlock_irqrestore(&notif_lock, flags);
		schedule_work(&sysfs_notify_work);
		return NOTIFY_OK;
	}
	spin_unlock_irqrestore(&notif_lock, flags);
	return NOTIFY_OK;
}

static struct notifier_block msm_perf_nb = {
	.notifier_call = msm_perf_core_ctl_notify,
};

static ssize_t show_aggr_big_nr(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	unsigned int val;

	spin_lock_irqsave(&notif_lock, flags);
	val = notif_aggr_big_nr;
	spin_unlock_irqrestore(&notif_lock, flags);
	return scnprintf(buf, PAGE_SIZE, "%u\n", val);
}

static ssize_t show_aggr_top_load(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	unsigned int val;

	spin_lock_irqsave(&notif_lock, flags);
	val = notif_aggr_top_load;
	spin_unlock_irqrestore(&notif_lock, flags);
	return scnprintf(buf, PAGE_SIZE, "%u\n", val);
}

static ssize_t show_top_load_cluster(struct kobject *kobj,
				     struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	unsigned int c0, c1, c2;

	spin_lock_irqsave(&notif_lock, flags);
	c0 = notif_top_load[0];
	c1 = notif_top_load[1];
	c2 = notif_top_load[2];
	spin_unlock_irqrestore(&notif_lock, flags);
	return scnprintf(buf, PAGE_SIZE, "%u %u %u\n", c0, c1, c2);
}

static ssize_t show_curr_cap_cluster(struct kobject *kobj,
				     struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	unsigned int c0, c1, c2;

	spin_lock_irqsave(&notif_lock, flags);
	c0 = notif_curr_cap[0];
	c1 = notif_curr_cap[1];
	c2 = notif_curr_cap[2];
	spin_unlock_irqrestore(&notif_lock, flags);
	return scnprintf(buf, PAGE_SIZE, "%u %u %u\n", c0, c1, c2);
}

static struct kobj_attribute aggr_big_nr_attr =
	__ATTR(aggr_big_nr, 0444, show_aggr_big_nr, NULL);
static struct kobj_attribute aggr_top_load_attr =
	__ATTR(aggr_top_load, 0444, show_aggr_top_load, NULL);
static struct kobj_attribute top_load_cluster_attr =
	__ATTR(top_load_cluster, 0444, show_top_load_cluster, NULL);
static struct kobj_attribute curr_cap_cluster_attr =
	__ATTR(curr_cap_cluster, 0444, show_curr_cap_cluster, NULL);

static struct attribute *notify_attrs[] = {
	&aggr_big_nr_attr.attr,
	&aggr_top_load_attr.attr,
	&top_load_cluster_attr.attr,
	&curr_cap_cluster_attr.attr,
	NULL,
};

static struct attribute_group notify_attr_group = {
	.attrs = notify_attrs,
};

static bool core_ctl_register;
static bool core_ctl_registered;
static bool perf_exiting;
static DEFINE_MUTEX(core_ctl_register_lock);

static int set_core_ctl_register(const char *val,
				 const struct kernel_param *kp)
{
	bool target;
	int ret;

	if (!val)
		return -EINVAL;

	ret = kstrtobool(val, &target);
	if (ret)
		return ret;

	mutex_lock(&core_ctl_register_lock);
	if (perf_exiting || !notify_kobj) {
		ret = -ENODEV;
		goto out;
	}

	if (target == core_ctl_registered)
		goto out;

	if (target)
		core_ctl_notifier_register(&msm_perf_nb);
	else
		core_ctl_notifier_unregister(&msm_perf_nb);

	core_ctl_registered = target;
	core_ctl_register = target;
out:
	mutex_unlock(&core_ctl_register_lock);
	return ret;
}

static const struct kernel_param_ops param_ops_cc_register = {
	.set = set_core_ctl_register,
	.get = param_get_bool,
};
module_param_cb(core_ctl_register, &param_ops_cc_register,
		&core_ctl_register, 0644);

static struct kobject *events_kobj;

static ssize_t show_cpu_hotplug(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "\n");
}

static struct kobj_attribute cpu_hotplug_attr =
	__ATTR(cpu_hotplug, 0444, show_cpu_hotplug, NULL);

static struct attribute *events_attrs[] = {
	&cpu_hotplug_attr.attr,
	NULL,
};

static struct attribute_group events_attr_group = {
	.attrs = events_attrs,
};

static int init_notify_group(void)
{
	struct kobject *module_kobj;
	int ret;

	module_kobj = kset_find_obj(module_kset, KBUILD_MODNAME);
	if (!module_kobj)
		return -ENOENT;

	notify_kobj = kobject_create_and_add("notify", module_kobj);
	kobject_put(module_kobj);
	if (!notify_kobj)
		return -ENOMEM;

	ret = sysfs_create_group(notify_kobj, &notify_attr_group);
	if (ret) {
		kobject_put(notify_kobj);
		notify_kobj = NULL;
	}
	return ret;
}

static int init_events_group(void)
{
	struct kobject *module_kobj;
	int ret;

	module_kobj = kset_find_obj(module_kset, KBUILD_MODNAME);
	if (!module_kobj)
		return -ENOENT;

	events_kobj = kobject_create_and_add("events", module_kobj);
	kobject_put(module_kobj);
	if (!events_kobj)
		return -ENOMEM;

	ret = sysfs_create_group(events_kobj, &events_attr_group);
	if (ret) {
		kobject_put(events_kobj);
		events_kobj = NULL;
	}
	return ret;
}

static void refresh_all_online_policies(void)
{
	cpumask_var_t mask;
	unsigned int cpu;

	if (alloc_cpumask_var(&mask, GFP_KERNEL)) {
		get_online_cpus();
		cpumask_copy(mask, cpu_online_mask);
		put_online_cpus();
		update_affected_policies(mask);
		free_cpumask_var(mask);
		return;
	}

	get_online_cpus();
	for_each_online_cpu(cpu)
		cpufreq_update_policy(cpu);
	put_online_cpus();
}

static int __init msm_performance_init(void)
{
	unsigned int cpu;
	int ret;

	for_each_present_cpu(cpu) {
		per_cpu(perf_limits, cpu).min = 0;
		per_cpu(perf_limits, cpu).max = UINT_MAX;
	}

	perf_exiting = false;
	core_ctl_register = false;
	core_ctl_registered = false;

	ret = cpufreq_register_notifier(&perf_cpufreq_nb,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;

	ret = init_notify_group();
	if (ret)
		goto err_unregister_cpufreq;

	ret = init_events_group();
	if (ret)
		goto err_put_notify;

	return 0;

err_put_notify:
	if (notify_kobj) {
		sysfs_remove_group(notify_kobj, &notify_attr_group);
		kobject_put(notify_kobj);
		notify_kobj = NULL;
	}
err_unregister_cpufreq:
	cpufreq_unregister_notifier(&perf_cpufreq_nb,
				    CPUFREQ_POLICY_NOTIFIER);
	return ret;
}

static void __exit msm_performance_exit(void)
{
	mutex_lock(&core_ctl_register_lock);
	perf_exiting = true;
	if (core_ctl_registered) {
		core_ctl_notifier_unregister(&msm_perf_nb);
		core_ctl_registered = false;
		core_ctl_register = false;
	}
	mutex_unlock(&core_ctl_register_lock);

	cancel_work_sync(&sysfs_notify_work);

	cpufreq_unregister_notifier(&perf_cpufreq_nb,
				    CPUFREQ_POLICY_NOTIFIER);
	refresh_all_online_policies();

	if (events_kobj) {
		sysfs_remove_group(events_kobj, &events_attr_group);
		kobject_put(events_kobj);
		events_kobj = NULL;
	}

	if (notify_kobj) {
		sysfs_remove_group(notify_kobj, &notify_attr_group);
		kobject_put(notify_kobj);
		notify_kobj = NULL;
	}
}

late_initcall(msm_performance_init);
module_exit(msm_performance_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Minimal msm_performance driver for QTI perf HAL");
