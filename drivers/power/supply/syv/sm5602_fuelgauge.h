/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2018 SiliconMitus
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 */

#ifndef __SM5602_FG_HEADER__
#define __SM5602_FG_HEADER__

#include <linux/srcu.h>
#include <linux/rculist.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>
#include <linux/kthread.h>
#include <linux/string.h>
#include <linux/regmap.h>
#include <linux/ratelimit.h>
#include <linux/qcom-pmic-voter.h>
#include "bq2589x_charger.h"

//#define ENABLE_MIX_COMP
//#define ENABLE_VLCM_MODE
#define ENABLE_TEMBASE_ZDSCON
#define ENABLE_IOCV_ADJ
#define ENABLE_NTC_COMPENSATION
#define ENABLE_TEMP_AVG
#define ENABLE_CURRENT_AVG
#define ENABLE_VOLT_AVG

#define FG_INIT_MARK			0xA000

#define FG_PARAM_UNLOCK_CODE		0x3700
#define FG_PARAM_LOCK_CODE		0x0000
#define FG_TABLE_LEN			0x18
#define FG_ADD_TABLE_LEN		0x8
#define FG_INIT_B_LEN			0x7

/* CNTL register bit-fields */
#define ENABLE_EN_TEMP_IN		0x0200
#define ENABLE_EN_TEMP_EX		0x0400
#define ENABLE_EN_BATT_DET		0x0800
#define ENABLE_IOCV_MAN_MODE		0x1000
#define ENABLE_FORCED_SLEEP		0x2000
#define ENABLE_SLEEPMODE_EN		0x4000
#define ENABLE_SHUTDOWN			0x8000

#define FG_REG_DEVICE_ID		0x00
#define FG_REG_CNTL			0x01
#define FG_REG_INT			0x02
#define FG_REG_INT_MASK			0x03
#define FG_REG_STATUS			0x04
#define FG_REG_SOC			0x05
#define FG_REG_OCV			0x06
#define FG_REG_VOLTAGE			0x07
#define FG_REG_CURRENT			0x08
#define FG_REG_TEMPERATURE_IN		0x09
#define FG_REG_TEMPERATURE_EX		0x0A
#define FG_REG_SOC_CYCLE		0x0B
#define FG_REG_V_L_ALARM		0x0C
#define FG_REG_V_H_ALARM		0x0D
#define FG_REG_A_H_ALARM		0x0E
#define FG_REG_T_IN_H_ALARM		0x0F
#define FG_REG_SOC_L_ALARM		0x10
#define FG_REG_FG_OP_STATUS		0x11
#define FG_REG_TOPOFFSOC		0x12
#define FG_REG_PARAM_CTRL		0x13
#define FG_REG_SHUTDOWN			0x14
#define FG_REG_SOC_CYCLE_CFG		0x15
#define FG_REG_VIT_PERIOD		0x1A
#define FG_REG_CURRENT_RATE		0x1B
#define FG_REG_ALPHA			0x20
#define FG_REG_BETA			0x21
#define FG_REG_RS			0x24
#define FG_REG_RS_1			0x25
#define FG_REG_RS_2			0x26
#define FG_REG_RS_3			0x27
#define FG_REG_RS_0			0x29
#define FG_REG_END_V_IDX		0x2F
#define FG_REG_START_LB_V		0x30
#define FG_REG_START_CB_V		0x38
#define FG_REG_START_LB_I		0x40
#define FG_REG_START_CB_I		0x48
#define FG_REG_FCC			0x62
#define FG_REG_VOLT_CAL			0x70
#define FG_REG_CURR_OFFSET		0x73
#define FG_REG_CURR_SLOPE		0x74
#define FG_REG_CURR_IN_OFFSET		0x75
#define FG_REG_CURR_IN_SLOPE		0x76
#define FG_REG_RMC			0x84
#define FG_REG_SRADDR			0x8C
#define FG_REG_SRDATA			0x8D
#define FG_REG_SWADDR			0x8E
#define FG_REG_SWDATA			0x8F
#define FG_REG_MISC			0x90
#define FG_REG_RESET			0x91
#define FG_REG_RSNS_SEL			0x95
#define FG_REG_VOL_COMP			0x96
#define FG_REG_AGING_CTRL		0x9C

#define FG_TEMP_TABLE_CNT_MAX		1001
#define FG_PARAM_VERSION		0x1E

#define FG_INIT_DISABLED_BIT		0x0010
#define FG_INIT_DISABLED_MASK		0x0010

#define EX_TEMP_MIN			(-20)
#define EX_TEMP_MAX			80

#define SM_RAW_SOC_FULL			990	/* 99.0% — tracking target */
#define SM_RECHARGE_SOC			981	/* 98.1% — recharge trigger */

#define MONITOR_WORK_10S		10
#define MONITOR_WORK_5S			5
#define MONITOR_WORK_1S			1

#define BMS_FG_VERIFY			"BMS_FG_VERIFY"
#define BMS_FC_VOTER			"BMS_FC_VOTER"

#ifdef ENABLE_TEMBASE_ZDSCON
#define ZDSCON_ACT_TEMP_GAP		150
#define T_GAP_DENOM			50
#define HMINMAN_T_VALUE_FACT		125
#define I_GAP_DENOM			1000
#define HMINMAN_I_VALUE_FACT		150
#endif

#ifdef ENABLE_IOCV_ADJ
#define IOCV_MAX_ADJ_LEVEL		0x1F33
#define IOCV_MIN_ADJ_LEVEL		0x1D70
#define IOCI_MAX_ADJ_LEVEL		0x1000
#define IOCI_MIN_ADJ_LEVEL		0xCC
#define IOCV_I_SLOPE			100
#define IOCV_I_OFFSET			0
#endif

#ifdef ENABLE_NTC_COMPENSATION
#define OVERHEAT_TH_DEG			500
#define COLD_TH_DEG			0
#endif

#define BATT_MA_AVG_SAMPLES		5
#define BATT_TEMP_AVG_SAMPLES		10
#define BATT_VOLT_AVG_SAMPLES		5

/*
 * Valid range for temp comp/cal denominators (degC step). The DTS uses 2..11;
 * the gap is in 0.1 degC and never exceeds ~150 degC, so larger values are
 * meaningless (always yield 0) and only risk overflow in denom * 10.
 */
#define SM_TEMP_DENOM_MIN		1
#define SM_TEMP_DENOM_MAX		100

#define SM_RL_SLOTS	16
#define SM_RL_INTERVAL	(5 * HZ)
#define SM_RL_BURST	1

#ifdef __COUNTER__
#define _SM_ID()	__COUNTER__
#else
#define _SM_ID()	__LINE__
#endif

/* SM5602 general 16-bit register field masks */
#define FG_REG_SIGN_BIT			0x8000U /* bit 15: sign flag (1 = negative) */
#define FG_REG_MAG_MASK			0x7FFFU /* bit 14:0: magnitude field */
#define FG_REG_OCV_LOW_MASK		0x0FFFU /* bit 11:0: OCV low nibbles */
#define FG_REG_TEMP_IN_MAG_MASK		0x00FFU /* bit 7:0: internal temp magnitude */
#define FG_REG_CYCLE_MASK		0x01FFU /* bit 8:0: cycle count field */

/* IOCV Sample tracking constants */
#define FG_IOCV_CURR_IDX_OFFSET		0x10 /* current sample index = volt index + 0x10 */
#define FG_IOCV_BUSY_BIT		0x8000U /* SRDATA bit 15: conversion still running */
#define FG_IOCV_CURR_SIGN_BIT		0x4000 /* bit 14: current sign in sample */
#define FG_IOCV_CURR_MAG_MASK		0x3FFF /* bit 13:0: current magnitude in sample */

/* i_offset encoding markers */
#define FG_I_OFFSET_POS_BIT		0x0080 /* bit 7: positive sign marker */

/* IOCV Configuration margins */
#define FG_IOCV_CB_PRESENT_BIT		0x0010 /* END_V_IDX bit 4: CB samples valid */
#define FG_IOCV_IDX_CNT_MASK		0x000F /* END_V_IDX bit 3:0: sample count */
#define FG_IOCV_I_OFFSET_MARGIN		0x14 /* ±20 LSB: threshold for zero-current */
#define FG_IOCV_I_VSET_MARGIN		0x67 /* ±103 LSB: threshold for V selection */

/* SOC_L_ALARM register field masks */
#define FG_SOC1_MASK			0x001F /* bit 4:0: LOW_SOC1 threshold */
#define FG_SOC2_MASK			0x1F00 /* bit 12:8: LOW_SOC2 threshold */
#define FG_SOC2_SHIFT			8

/* V_ALARM register range select bit */
#define FG_VALARM_RANGE_HI		0x0100 /* 1 = range 3V–4V, 0 = range 2V–3V */
#define FG_VALARM_RANGE_MASK		0xFEFF /* mask to clear range bit */

/* T_IN_H_ALARM register field encoding */
#define FG_TEMP_IN_SIGN_HI		0x8000 /* bit 15: T_HIGH is negative */
#define FG_TEMP_IN_SIGN_LO		0x0080 /* bit 7: T_LOW is negative */
#define FG_TEMP_IN_MAG7_MASK		0x7F /* 7-bit magnitude mask */

/* FG_OP_STATUS param window ready */
#define FG_OP_STATUS_PARAM_RDY		0x03 /* bits 1:0: param window open */

/* DEVICE_ID register field masks */
#define FG_DEV_REVISION_MASK		0x000F /* bit 3:0: revision_id */
#define FG_DEV_ID_MASK			0x00F0 /* bit 7:4: device_id */
#define FG_DEV_ID_SHIFT			4
#define FG_DEV_ID_SM5602		0x0001 /* expected device_id */

/* SWADDR targets for indirect register access */
#define FG_SWADDR_T_EX_L_ALARM		0x6A
#define FG_SWADDR_T_EX_H_ALARM		0x6B
#define FG_SWADDR_IOCV_MAN		0x75

/* IOCV OCV table fallback offset */
#define FG_IOCV_OCV_MIN_OFFSET		0x10 /* +16 LSB guard above table minimum */

/* Parameter version tracking masks */
#define COMMON_PARAM_MASK		0xFF00 /* bit 15:8: common param version */
#define COMMON_PARAM_SHIFT		8
#define BATTERY_PARAM_MASK		0x00FF /* bit 7:0: battery param version */

/* Default registers fallbacks */
#define FG_MISC_DEFAULT			0x0800 /* default MISC register value */

/* NTC special read range guards */
#define FG_TEMP_EX_INVALID_LOW		0x8001U /* NTC special range: lower bound */
#define FG_TEMP_EX_INVALID_HIGH		0x823BU /* NTC special range: upper bound */

enum fg_update_idx {
	FG_UPDATE_STATUS = 0,
	FG_UPDATE_SOC,
	FG_UPDATE_VOLT,
	FG_UPDATE_TEMP,
	FG_UPDATE_CYCLE,
	FG_UPDATE_CURRENT,
	FG_UPDATE_OCV,
	FG_UPDATE_FCC,
	FG_UPDATE_RMC,
	FG_UPDATE_COUNT,
};

enum fg_device {
	SM5602,
};

enum fg_temp_type {
	TEMPERATURE_IN = 0,
	TEMPERATURE_EX,
};

enum fg_batt_table_type {
	BATTERY_TABLE0 = 0,
	BATTERY_TABLE1,
	BATTERY_TABLE2,
	BATTERY_TABLE_MAX,
};

enum fg_batt_vendor_type {
	BATTERY_VENDOR_NVT = 0,
	BATTERY_VENDOR_GY = 1,
	BATTERY_VENDOR_XWD = 2,
	BATTERY_VENDOR_UNKNOWN = 3,
};

struct batt_params {
	/* SOC */
	int	batt_raw_soc;
	int	batt_soc;

	/* Current averaging */
	int	batt_ma_samples_num;
	int	batt_ma_samples_index;
	int	batt_ma_avg_samples[BATT_MA_AVG_SAMPLES];
	int	batt_ma_avg;
	int	batt_ma_prev;
	int	batt_ma;

	/* Temperature averaging */
	int	batt_temp_samples_num;
	int	batt_temp_samples_index;
	int	batt_temp_avg_samples[BATT_TEMP_AVG_SAMPLES];
	int	batt_temp_avg;
	int	batt_temp_prev;
	int	batt_temp;

	/* Voltage averaging */
	int	batt_volt_samples_num;
	int	batt_volt_samples_index;
	int	batt_volt_avg_samples[BATT_VOLT_AVG_SAMPLES];
	int	batt_volt_avg;
	int	batt_volt_prev;
	int	batt_volt;
};

#ifdef CONFIG_BATT_VERIFY_BY_DS28E16
struct verify_params {
	int	authen_result;
	int	chip_ok;
	u8	romid[8];
	u8	ds_status[8];
	u8	page0_data[16];
};
#endif

/* Repeated en/denom/fact pattern for FG temperature offset */
struct sm_temp_comp {
	bool	en;
	int	denom;
	int	fact;
};

/* Repeated en + positive/negative denom/fact pattern for temperature calibration */
struct sm_temp_cal {
	bool	en;
	int	p_denom;
	int	p_fact;
	int	n_denom;
	int	n_fact;
};

/* Temperature compensation parameters */
struct sm_fg_temp_comp {
	int			n_tempoff;
	int			n_tempoff_offset;
	int			temp_std;
	struct sm_temp_comp	high_fg_offset;
	struct sm_temp_comp	low_fg_offset;
	struct sm_temp_cal	high_fg_cal;
	struct sm_temp_cal	low_fg_cal;
	struct sm_temp_cal	high_cal;
	struct sm_temp_cal	low_cal;
#ifdef ENABLE_NTC_COMPENSATION
	u32			rtrace;
	u64			prev_corr_uv;
#endif
};

/* Battery tables and parameters */
struct sm_fg_batt_table {
	int	battery_id;
	int	battery_table_num;
	u32	common_param_version;
	u32	battery_param_version;
	int	battery_table[BATTERY_TABLE_MAX][FG_TABLE_LEN];
	u16	battery_temp_table[FG_TEMP_TABLE_CNT_MAX];
	int	alpha;
	int	beta;
	int	rs;
	int	rs_value[4];
	int	vit_period;
	int	mix_value;
	int	volt_cal;
	int	curr_offset;
	int	curr_slope;
	int	fcc;
	int	fcm_offset;
};

/* Device-tree configuration and alarms */
struct sm_fg_dt_cfg {
	bool	en_temp_ex;
	bool	en_temp_in;
	bool	en_batt_det;
	bool	iocv_man_mode;
	int	aging_ctrl;
	int	batt_rsns;
	int	cycle_cfg;
	int	fg_irq_set;
	int	misc;
	int	low_soc1;
	int	low_soc2;
	int	v_l_alarm;
	int	v_h_alarm;
	int	t_l_alarm_in;
	int	t_h_alarm_in;
	u32	t_l_alarm_ex;
	u32	t_h_alarm_ex;
};

struct sm_fg_chip {
	struct device		*dev;
	struct i2c_client	*client;
	struct regmap		*regmap;
	struct mutex		data_lock; /* Protects cached FG state and fg_init */
	u8			chip;
	u16			dev_id;
	atomic64_t		last_update_time[FG_UPDATE_COUNT];

	struct notifier_block	nb;
	struct notifier_block	chg_nb;
	struct bq2589x		*bq;
	struct ratelimit_state	rl_slots[SM_RL_SLOTS];

	/* Status flags */
	bool	first_boot;
	bool	batt_present;
	bool	batt_fc;
	bool	batt_ot;
	bool	batt_ut;
	bool	batt_soc1;
	bool	batt_socp;
	bool	batt_dsg;
	bool	bq_batt_fc;

	/* Cached measurements */
	int	batt_soc;
	int	batt_ocv;
	int	batt_fcc;
	int	batt_rmc;
	int	batt_volt;
	int	batt_temp;
	int	batt_curr;
	bool	is_charging;
	int	batt_soc_cycle;
	int	topoff_soc;
	int	topoff;
	int	topoff_margin;
	int	iocv_error_count;

	bool	usb_present;
	bool	batt_sw_fc;
	bool	fast_mode;
	bool	shutdown_delay_enable;
	bool	shutdown_delay;
	bool	last_shutdown_delay;
	bool	soc_smooth_initialized;
	s64	last_soc_change_time;
	int	ibat_pos_count;
	int	ibat_pos9_count;

	int	p_batt_voltage;

	/* Static config/calibration (filled once at probe, read-mostly) */
	struct sm_fg_dt_cfg	dt;
	struct sm_fg_batt_table	table;
	struct sm_fg_temp_comp	tcomp;

	struct kthread_worker		*main_worker;

	struct kthread_delayed_work	monitor_work;
	struct timer_list		overtemp_timer;
	struct work_struct		usb_notify_work;

	struct votable	*chg_dis_votable;

	u32	*dec_rate_seq;
	int	dec_rate_len;

	struct power_supply	*fg_psy;
	struct power_supply	*usb_psy;
	struct power_supply	*batt_psy;
	struct power_supply	*cp_psy;
#ifdef CONFIG_BATT_VERIFY_BY_DS28E16
	struct power_supply	*verify_psy;
#endif
	struct power_supply_desc fg_psy_d;

	struct batt_params	param;
#ifdef CONFIG_BATT_VERIFY_BY_DS28E16
	struct verify_params	vparam;
#endif

	bool		overtemp_delay_on;
	atomic_t	overtemp_allow_restart;

	bool	low_battery_power;
	unsigned long	low_batt_check_ts;

	bool	cp_work_flag;
	bool	monitor_stop;
	int	full_check;
	int	pooling_delay;
	atomic_t init_running;
};

#endif /* __SM5602_FG_HEADER__ */
