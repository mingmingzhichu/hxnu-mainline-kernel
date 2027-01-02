/*
 * The charger itself: the PM8150B's SMB5, driven by the kernel from the PMIC's SPMI channels.
 *
 * On this phone the charger sits on the PM8150B (SPMI slave 2): its charger block (CHGR, peripheral 0x10),
 * DCDC (0x11), USB input (USBIN, 0x13), Type-C (0x15) and MISC (0x16). Until here the charger was the resident
 * UEFI's: xnuloader called Qualcomm's charger driver's GetChargingAction / TakeAction every 5 s, and whatever
 * current that state machine chose for the port was all the phone got. With the port on a computer it held the
 * charging to a trickle (about 300 mA measured), and while the phone ran its own system nothing in the OS could
 * ask for more, or for a wall charger's 5 V current.
 *
 * This driver sets the charger's input current limit (ICL, USBIN_ICL_CFG), the battery's fast-charge current
 * (FCC, CHGR_FCC_CFG) and the adapter allow mode from what the port says it is and how warm the battery is --
 * the same policy the 8150's upstream charger driver and the SM8150 ports' kernel-side charging use:
 *
 *   port type    BC1.2 APSD's result (USBIN_APSD_RESULT) and Type-C's Rp (TYPEC_SINK_STATUS):
 *                a dedicated charger (DCP, QC2, QC3): 2000 mA in, 2000 mA to the battery at 5 V
 *                a charging downstream port (CDP): 1500 mA
 *                a computer's standard port (SDP): left as it is (500 mA)
 *                Type-C 3 A source: 3000 mA; 1.5 A / OCP: 1500 mA; a cable whose Type-C status is up while
 *                BC1.2 has no result yet (APSD not done): 1500 mA, keeping the input limit the firmware
 *                set; an untyped port: 1000 mA
 *   temperature  the battery's from Darwin's power source (darwin_battery_temperature(), battery=1): the
 *                plan's cell limits (1500 mA over 43 C or under 10 C, 2000 mA over 40 C, 1000 mA on the
 *                charger's own soft JEITA flag, the 500 mA floor while hard JEITA or over 45 C), unchanged
 *                while the temperature is not known
 *
 * The port's Type-C and BC1.2 readings are the charger hardware's own; the battery's temperature is the one
 * Darwin is shown. This driver does not negotiate Qualcomm's 9 V high-voltage mode (QC2/QC3's HVDCP) or USB
 * Power Delivery: the charger stays at 5 V and takes the current above. The UEFI charger also stays out of
 * the way: once the driver has its channels, it sets the shared page's kernel_charger word (battery.c,
 * darwin_battery_share_takeover()); xnuloader's charger_poll() keeps reading the battery through UEFI for the
 * cache, but stops calling TakeAction, so the firmware no longer writes the limits under this driver.
 *
 * Registers and policy from the vendor's SMB5 driver (Linux's qcom-spmi-smb5 / smb5-reg.h: the PM8150B's
 * SMB5 is register-compatible with the PM8150B charger tables) and the SM8150 ports' usbhost_pm8150b.h;
 * channels and the arbiter from bsd/dev/board/soc/spmi.h. Every write is a single read-modify-write of the
 * register, and the values are read back at the next look (2 s), so a write the charger refused is tried
 * again rather than assumed.
 *
 * Nothing here is done unless a boot-arg asks for it:
 *
 *   charger=1  the kernel drives the PM8150B's charger limits (the board's feature "charger-smb5" and SPMI
 *              channels are required first). Without it the firmware's charger keeps the charger as before.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/battery.h>
#include <sys/board/drivers.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "log.h"
#define printf darwin_say

#include "mmio.h"
#include "time.h"
#include "spmi.h"

/* the PM8150B's peripherals: slave 2, peripheral in the low byte (as in spmi.h's SPMI_ID_OF) */
#define PM8150B_CHGR            0x210u
#define PM8150B_DCDC            0x211u
#define PM8150B_USBIN           0x213u
#define PM8150B_TYPEC           0x215u
#define PM8150B_MISC            0x216u

/* CHGR */
#define CHGR_STATUS_1           0x06
#define CHGR_TEMP_STATUS        0x0d
#define CHGR_ENABLE_CMD         0x42
#define CHGR_CFG2               0x51
#define CHGR_FCC_CFG            0x61
#define CHGR_JEITA_CFG          0x90
#define CHGR_CFG2_EN_SRC_PIN    0x80u
#define CHGR_STATE_MASK         0x07u

/* DCDC */
#define DCDC_AICL_ICL_STATUS    0x08

/* USBIN */
#define USBIN_APSD_STATUS       0x07
#define USBIN_APSD_RESULT       0x08
#define USBIN_QC_STATUS         0x09
#define USBIN_INT_RT_STS        0x10
#define USBIN_RT_PLUGIN         0x10u   /* (1u << 4) a cable is on the port */
#define USBIN_ICL_CMD           0x42
#define USBIN_ADAPTER_ALLOW     0x60
#define USBIN_OPTIONS_1         0x62
#define USBIN_LOAD_CFG          0x65
#define USBIN_ICL_OPTIONS       0x66
#define USBIN_ICL_CFG           0x70
#define USBIN_HVDCP_ENABLE      0x04u   /* (1u << 2) */
#define USBIN_ICL_MODE_CHG      0x01u
#define USBIN_ICL_OVERRIDE      0x01u
#define USBIN_ICL_AFTER_APSD    0x10u

/* MISC */
#define MISC_AICL_CMD           0x44
#define MISC_RERUN_AICL         0x01u

/* TYPEC */
#define TYPEC_SINK_STATUS       0x06
#define TYPEC_SNK_RP_SHORT      0x01u   /* (1u << 0) */
#define TYPEC_SNK_RP_3P0        0x02u   /* (1u << 1) */
#define TYPEC_SNK_RP_1P5        0x04u   /* (1u << 2) */
#define TYPEC_SNK_RP_STD        0x08u   /* (1u << 3) */
#define TYPEC_SNK_RP_MASK       (TYPEC_SNK_RP_SHORT | TYPEC_SNK_RP_3P0 | TYPEC_SNK_RP_1P5 | TYPEC_SNK_RP_STD)
#define TYPEC_SNK_DAM_3000      0x10u   /* (1u << 4) */
#define TYPEC_SNK_DAM_1500      0x20u   /* (1u << 5) */
#define TYPEC_SNK_DAM_500       0x40u   /* (1u << 6) */
#define TYPEC_SNK_DAM_MASK      (TYPEC_SNK_DAM_3000 | TYPEC_SNK_DAM_1500 | TYPEC_SNK_DAM_500)

#define SMB5_CURRENT_STEP_MA    50u

/* APSD status / result bits */
#define SMB5_APSD_DONE          0x01u   /* (1u << 0) */
#define SMB5_APSD_QC_AUTH_DONE  0x04u   /* (1u << 2) */
#define SMB5_APSD_SDP           0x01u   /* (1u << 0) */
#define SMB5_APSD_OCP           0x02u   /* (1u << 1) */
#define SMB5_APSD_CDP           0x04u   /* (1u << 2) */
#define SMB5_APSD_DCP           0x08u   /* (1u << 3) */
#define SMB5_APSD_FLOAT         0x10u   /* (1u << 4) */
#define SMB5_APSD_QC2           0x20u   /* (1u << 5) */
#define SMB5_APSD_QC3           0x40u   /* (1u << 6) */
#define SMB5_APSD_FAST_MASK     (SMB5_APSD_DCP | SMB5_APSD_QC2 | SMB5_APSD_QC3)

/* adapter allow: 5 V only; the other values are the charger's own modes the 9 V paths use */
#define SMB5_ADAPTER_ALLOW_5V   0x00u
#define SMB5_ADAPTER_ALLOW_5V_TO_9V 0x08u

/* CHGR status 1 / JEITA / temperature status bits */
#define SMB5_CHG_DISABLED       7u
#define SMB5_JEITA_HARDLIMIT    0x10u   /* (1u << 4) */
#define SMB5_JEITA_HOT_SL_CCC   0x02u   /* (1u << 1) */
#define SMB5_JEITA_COLD_SL_CCC  0x01u   /* (1u << 0) */
#define SMB5_JEITA_REQUIRED     (SMB5_JEITA_HARDLIMIT | SMB5_JEITA_HOT_SL_CCC | SMB5_JEITA_COLD_SL_CCC)
#define SMB5_TEMP_SOFT_HOT      0x20u   /* (1u << 5) */
#define SMB5_TEMP_SOFT_COLD     0x10u   /* (1u << 4) */
#define SMB5_TEMP_HARD_HOT      0x08u   /* (1u << 3) */
#define SMB5_TEMP_HARD_COLD     0x04u   /* (1u << 2) */
#define SMB5_TEMP_SOFT_MASK     (SMB5_TEMP_SOFT_HOT | SMB5_TEMP_SOFT_COLD)     /* (the hard faults, beside them, are known here) */

/* the current limits (mA): the policy's table and the charger's 50 mA steps */
#define SMB5_DCP_ICL_MAX_MA     2000u
#define SMB5_FAST_ICL_MAX_MA    3000u
#define SMB5_TYPEC_3A_ICL_MA    3000u
#define SMB5_FLOAT_MA           1000u
#define SMB5_FAST_FCC_MAX_MA    3000u
#define SMB5_SOFT_LIMIT_MA      1000u
#define SMB5_UNTYPED_MA         1500u
#define SMB5_SAFE_ICL_MA        500u
#define SMB5_SAFE_FCC_MA        500u

struct smb5_chan {
	const char *name;
	uint16_t id;                /* slave << 8 | peripheral */
	uint32_t index, owner;
	vm_offset_t observer, write;
	bool found;
};

struct smb5_regs {
	uint8_t apsd_status, apsd_result, typec_sink, allow, options, icl, fcc, temp_status, jeita_cfg;
};

struct smb5_plan {
	bool permit_write, hvdcp_enable;
	uint8_t adapter_allow;
	unsigned voltage_mv, icl_ma, fcc_ma;
};

struct smb5_apply_result {
	struct smb5_plan plan;
	bool changed, ok;
	unsigned writes;
};

static struct darwin_spmi arb;
static struct smb5_chan smb5_chgr = { .name = "chgr", .id = PM8150B_CHGR };
static struct smb5_chan smb5_dcdc = { .name = "dcdc", .id = PM8150B_DCDC };
static struct smb5_chan smb5_usbin = { .name = "usbin", .id = PM8150B_USBIN };
static struct smb5_chan smb5_typec = { .name = "typec", .id = PM8150B_TYPEC };
static struct smb5_chan smb5_misc = { .name = "misc", .id = PM8150B_MISC };

static bool charger_active, fastcharge_active;
static uint32_t polls, read_failures, write_failures;
static volatile bool leaving, busy;

enum smb5_target {
	SMB5_TARGET_USBIN,
	SMB5_TARGET_CHGR,
	SMB5_TARGET_MISC,
};

static const char *
smb5_read_chan(const struct smb5_chan *c, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem;

	if (!c->found || c->observer == 0) {
		return "no channel";
	}
	for (unsigned attempt = 0; attempt < 3; attempt++) {
		darwin_spmi_lock();
		problem = darwin_spmi_read(c->observer, reg, bytes, count);
		darwin_spmi_unlock();
		if (problem == NULL) {
			return NULL;
		}
	}
	return problem;
}

static const char *
smb5_write_chan(const struct smb5_chan *c, uint8_t reg, uint8_t value)
{
	const char *problem;

	if (!c->found || c->write == 0) {
		return "not writable";
	}
	for (unsigned attempt = 0; attempt < 3; attempt++) {
		darwin_spmi_lock();
		problem = darwin_spmi_write(c->write, reg, value);
		darwin_spmi_unlock();
		if (problem == NULL) {
			return NULL;
		}
	}
	return problem;
}

static bool
smb5_writable(void)
{
	return smb5_chgr.found && smb5_dcdc.found && smb5_usbin.found &&
	    smb5_chgr.owner == arb.system && smb5_dcdc.owner == arb.system && smb5_usbin.owner == arb.system &&
	    smb5_chgr.write != 0 && smb5_usbin.write != 0;
}

static bool
smb5_write_reg(enum smb5_target target, uint8_t reg, uint8_t value)
{
	const struct smb5_chan *c = target == SMB5_TARGET_CHGR ? &smb5_chgr :
	    target == SMB5_TARGET_USBIN ? &smb5_usbin : &smb5_misc;

	return smb5_write_chan(c, reg, value) == NULL;
}

static void
smb5_find(struct smb5_chan *c)
{
	bool ours = false;
	int n = darwin_spmi_find(&arb, c->id, &ours);

	c->found = false;
	c->index = 0;
	c->owner = 0;
	c->observer = 0;
	c->write = 0;
	if (n < 0) {
		return;
	}
	c->found = true;
	c->index = (uint32_t)n;
	c->owner = darwin_spmi_channel_owner(&arb, c->index);
	c->observer = darwin_spmi_observer(&arb, c->index);
	if (ours) {
		c->write = darwin_spmi_map_write(&arb, c->index);
	}
}

/* the port's Type-C current advertisement, as typec_pm8150b.h of the SM8150 ports reads TYPEC_SINK_STATUS */
static unsigned
smb5_typec_rp_ma(uint8_t sink)
{
	if (sink & TYPEC_SNK_DAM_MASK) {
		return sink & TYPEC_SNK_DAM_3000 ? 3000u : sink & TYPEC_SNK_DAM_1500 ? 1500u : 500u;
	}
	switch (sink & TYPEC_SNK_RP_MASK) {
	case TYPEC_SNK_RP_3P0:
		return 3000u;
	case TYPEC_SNK_RP_1P5:
		return 1500u;
	case TYPEC_SNK_RP_STD:
		return 500u;
	default:
		return 0u;
	}
}

/*
 * A charger the policy below may drive: easy to see as such on this charger, and of the types whose current
 * the policy reads (a dedicated charger, a charging port, a Type-C source that advertises current, or one
 * BC1.2 could only call over-current / floating).
 */
static bool
smb5_fastcharge_eligible(uint8_t apsd_status, uint8_t apsd_result)
{
	return (apsd_status & SMB5_APSD_DONE) != 0 && (apsd_result & SMB5_APSD_FAST_MASK) != 0 &&
	    !(apsd_result & (SMB5_APSD_SDP | SMB5_APSD_CDP));
}

/* the policy's currents from the port and the battery's temperature, copied from the SM8150 ports' driver */
static struct smb5_plan
smb5_plan_fastcharge(const struct smb5_regs *regs, int battery_temp_c)
{
	struct smb5_plan plan = {
		.permit_write = false,
		.hvdcp_enable = false,
		.adapter_allow = SMB5_ADAPTER_ALLOW_5V,
		.voltage_mv = 5000u,
		.icl_ma = SMB5_SAFE_ICL_MA,
		.fcc_ma = SMB5_SAFE_FCC_MA,
	};
	bool apsd_done, is_dcp_hvdcp, is_cdp, is_ocp, is_float, is_typec_high, attached_unknown;
	unsigned rp_ma, base_icl, base_fcc, icl_now;

	if (regs->apsd_result & SMB5_APSD_SDP) {
		return plan;
	}
	if ((regs->jeita_cfg & SMB5_JEITA_REQUIRED) != SMB5_JEITA_REQUIRED) {
		return plan;
	}
	apsd_done = (regs->apsd_status & SMB5_APSD_DONE) != 0;
	is_dcp_hvdcp = apsd_done && (regs->apsd_result & SMB5_APSD_FAST_MASK) != 0;
	is_cdp = apsd_done && (regs->apsd_result & SMB5_APSD_CDP) != 0;
	is_ocp = apsd_done && (regs->apsd_result & SMB5_APSD_OCP) != 0;
	is_float = apsd_done && (regs->apsd_result & SMB5_APSD_FLOAT) != 0;
	rp_ma = smb5_typec_rp_ma(regs->typec_sink);
	/*
	 * A port whose Type-C status is there (the cable seen) but whose BC1.2 APSD has not finished -- or
	 * never ran -- is not known to be a computer's SDP: the SDP is a result bit, and wait for it rather
	 * than leave the firmware's UEFI TakeAction it no longer runs with 500 mA to the battery (less than
	 * a running system draws, so the battery went down on the cable). Treated as untyped: 1.5 A in and
	 * to the battery, the input limit the loader's firmware set stays the ceiling.
	 */
	attached_unknown = !apsd_done && regs->typec_sink != 0;
	is_typec_high = rp_ma >= 1500u || attached_unknown;
	if (!is_dcp_hvdcp && !is_cdp && !is_typec_high && !is_ocp && !is_float) {
		return plan;
	}
	if (battery_temp_c <= -100) {
		return plan;
	}

	plan.permit_write = true;
	if ((regs->temp_status & ~SMB5_TEMP_SOFT_MASK) != 0 || battery_temp_c > 45 || battery_temp_c < 5) {
		return plan;
	}

	base_icl = is_dcp_hvdcp ? SMB5_DCP_ICL_MAX_MA :
	    is_cdp ? 1500u : rp_ma >= 3000u ? SMB5_TYPEC_3A_ICL_MA :
	    (is_typec_high || is_ocp) ? 1500u : SMB5_FLOAT_MA;
	base_fcc = is_dcp_hvdcp ? SMB5_DCP_ICL_MAX_MA :
	    is_cdp ? 1500u : rp_ma >= 3000u ? SMB5_FAST_FCC_MAX_MA :
	    (is_typec_high || is_ocp) ? 1500u : SMB5_FLOAT_MA;

	if (!apsd_done && !attached_unknown) {
		base_icl = base_icl < SMB5_UNTYPED_MA ? base_icl : SMB5_UNTYPED_MA;
		base_fcc = base_fcc < SMB5_UNTYPED_MA ? base_fcc : SMB5_UNTYPED_MA;
	}
	if (attached_unknown) {
		/* what the firmware already allows on the input stays (it does not get lowered here) */
		icl_now = (unsigned)regs->icl * SMB5_CURRENT_STEP_MA;
		if (icl_now > base_icl) {
			base_icl = icl_now;
		}
	}

	if ((regs->temp_status & SMB5_TEMP_SOFT_MASK) != 0) {
		plan.icl_ma = base_icl < SMB5_SOFT_LIMIT_MA ? base_icl : SMB5_SOFT_LIMIT_MA;
		plan.fcc_ma = base_fcc < SMB5_SOFT_LIMIT_MA ? base_fcc : SMB5_SOFT_LIMIT_MA;
		return plan;
	}

	if (battery_temp_c > 43 || battery_temp_c < 10) {
		plan.icl_ma = base_icl < 1500u ? base_icl : 1500u;
		plan.fcc_ma = base_fcc < 1500u ? base_fcc : 1500u;
		return plan;
	}

	if (battery_temp_c > 40) {
		plan.icl_ma = base_icl < 2000u ? base_icl : 2000u;
		plan.fcc_ma = base_fcc < 2000u ? base_fcc : 2000u;
	} else {
		plan.icl_ma = base_icl;
		plan.fcc_ma = base_fcc;
	}

	return plan;
}

/*
 * The charger's own current-mode control: high-current mode on, the ICL override cleared, and (while the port
 * is fast) the input limit allowed to follow BC1.2's result. The same three registers the SM8150 ports' driver
 * sets before its limits are taken; without it the ICL the hardware derives from BC1.2 can stay at the port's
 * default and the written ICL be ignored.
 */
static bool
smb5_icl_mode(bool after_apsd)
{
	static const uint8_t regs[] = { USBIN_ICL_OPTIONS, USBIN_ICL_CMD, USBIN_LOAD_CFG };
	static const uint8_t masks[] = { USBIN_ICL_MODE_CHG, USBIN_ICL_OVERRIDE, USBIN_ICL_AFTER_APSD };
	uint8_t values[3];
	uint8_t old, want;

	if (!smb5_writable()) {
		return false;
	}
	values[0] = USBIN_ICL_MODE_CHG;
	values[1] = 0;
	values[2] = after_apsd ? USBIN_ICL_AFTER_APSD : 0;
	for (unsigned i = 0; i < countof(regs); i++) {
		old = 0;
		if (smb5_read_chan(&smb5_usbin, regs[i], &old, 1) != NULL) {
			return false;
		}
		want = (uint8_t)((old & ~masks[i]) | values[i]);
		if (want == old) {
			continue;
		}
		if (smb5_write_chan(&smb5_usbin, regs[i], want) != NULL) {
			return false;
		}
		old = 0;
		if (smb5_read_chan(&smb5_usbin, regs[i], &old, 1) != NULL || (old & masks[i]) != values[i]) {
			return false;
		}
	}
	return true;
}

/*
 * Charging enabled: the charger block's command word bit 0, unless the hardware pin is the enable source
 * (CHGR_CFG2's EN_SRC_PIN). The firmware normally leaves it on; if a boot path left it off, this turns it on.
 */
static bool
smb5_enable_charging(void)
{
	uint8_t cfg2 = 0, cmd = 0, status = 0;
	bool ok;

	if (smb5_read_chan(&smb5_chgr, CHGR_CFG2, &cfg2, 1) != NULL ||
	    smb5_read_chan(&smb5_chgr, CHGR_ENABLE_CMD, &cmd, 1) != NULL) {
		return false;
	}
	if ((cfg2 & CHGR_CFG2_EN_SRC_PIN) != 0 || (cmd & 1u) != 0) {
		return true;
	}
	ok = smb5_write_chan(&smb5_chgr, CHGR_ENABLE_CMD, (uint8_t)(cmd | 1u)) == NULL;
	if (smb5_read_chan(&smb5_chgr, CHGR_STATUS_1, &status, 1) == NULL) {
		printf("smb5: charging was off (command %#x), enabled: %s, state now %u%s\n", (unsigned)cmd,
		    ok ? "ok" : "write failed", (unsigned)(status & CHGR_STATE_MASK),
		    (status & CHGR_STATE_MASK) == SMB5_CHG_DISABLED ? " (still disabled)" : "");
	}
	return ok;
}

/* back to the firmware's safe state: 5 V only, HVDCP off, 500 mA in and to the battery */
static bool
smb5_reset_safe(void)
{
	uint8_t options = 0;
	bool ok = true;

	if (smb5_read_chan(&smb5_usbin, USBIN_OPTIONS_1, &options, 1) == NULL) {
		ok = smb5_write_chan(&smb5_usbin, USBIN_OPTIONS_1, (uint8_t)(options & ~USBIN_HVDCP_ENABLE)) == NULL && ok;
	} else {
		ok = false;
	}
	ok = smb5_write_chan(&smb5_usbin, USBIN_ADAPTER_ALLOW, SMB5_ADAPTER_ALLOW_5V) == NULL && ok;
	ok = smb5_write_chan(&smb5_usbin, USBIN_ICL_CFG, (uint8_t)(SMB5_SAFE_ICL_MA / SMB5_CURRENT_STEP_MA)) == NULL && ok;
	ok = smb5_write_chan(&smb5_chgr, CHGR_FCC_CFG, (uint8_t)(SMB5_SAFE_FCC_MA / SMB5_CURRENT_STEP_MA)) == NULL && ok;
	(void)smb5_icl_mode(false);
	return ok;
}

/*
 * Write the plan's limits where they differ from what the charger has: adapter allow (5 V), the USBIN
 * options' HVDCP bit (off here), input current limit and battery fast-charge current. Nothing is written
 * when the plan says not to (an SDP, no charger, an unknown or too extreme temperature).
 */
static struct smb5_apply_result
smb5_apply_plan(const struct smb5_regs *regs, const struct smb5_plan *plan)
{
	struct smb5_apply_result res;
	uint8_t want_allow, want_options, want_icl, want_fcc;

	memset(&res, 0, sizeof(res));
	res.plan = *plan;
	res.ok = true;
	if (!plan->permit_write || !smb5_writable()) {
		return res;
	}
	want_allow = plan->adapter_allow;
	want_options = (uint8_t)((regs->options & ~USBIN_HVDCP_ENABLE) | (plan->hvdcp_enable ? USBIN_HVDCP_ENABLE : 0));
	want_icl = (uint8_t)(plan->icl_ma / SMB5_CURRENT_STEP_MA);
	want_fcc = (uint8_t)(plan->fcc_ma / SMB5_CURRENT_STEP_MA);

	if (regs->options != want_options && !plan->hvdcp_enable) {
		res.ok = smb5_write_reg(SMB5_TARGET_USBIN, USBIN_OPTIONS_1, want_options) && res.ok;
		res.changed = true;
		res.writes++;
	}
	if (regs->allow != want_allow) {
		res.ok = smb5_write_reg(SMB5_TARGET_USBIN, USBIN_ADAPTER_ALLOW, want_allow) && res.ok;
		res.changed = true;
		res.writes++;
	}
	if (regs->options != want_options && plan->hvdcp_enable) {
		res.ok = smb5_write_reg(SMB5_TARGET_USBIN, USBIN_OPTIONS_1, want_options) && res.ok;
		res.changed = true;
		res.writes++;
	}
	if (regs->icl != want_icl) {
		res.ok = smb5_write_reg(SMB5_TARGET_USBIN, USBIN_ICL_CFG, want_icl) && res.ok;
		res.changed = true;
		res.writes++;
	}
	if (regs->fcc != want_fcc) {
		res.ok = smb5_write_reg(SMB5_TARGET_CHGR, CHGR_FCC_CFG, want_fcc) && res.ok;
		res.changed = true;
		res.writes++;
	}
	return res;
}

static void
smb5_poll(void)
{
	uint8_t usbin_rt = 0, apsd[3] = { 0, 0, 0 }, allow = 0, options = 0, icl = 0, fcc = 0;
	uint8_t sink = 0, temp_status = 0, jeita = 0, aicl = 0;
	const char *problem;
	struct smb5_regs regs;
	struct smb5_plan plan;
	int temp_c;
	bool plugged;

	problem = smb5_read_chan(&smb5_usbin, USBIN_INT_RT_STS, &usbin_rt, 1);
	if (problem == NULL) {
		problem = smb5_read_chan(&smb5_usbin, USBIN_APSD_STATUS, apsd, (uint32_t)sizeof(apsd));
	}
	if (problem == NULL) {
		problem = smb5_read_chan(&smb5_usbin, USBIN_ADAPTER_ALLOW, &allow, 1);
	}
	if (problem == NULL) {
		problem = smb5_read_chan(&smb5_usbin, USBIN_OPTIONS_1, &options, 1);
	}
	if (problem == NULL) {
		problem = smb5_read_chan(&smb5_usbin, USBIN_ICL_CFG, &icl, 1);
	}
	if (problem == NULL) {
		problem = smb5_read_chan(&smb5_chgr, CHGR_FCC_CFG, &fcc, 1);
	}
	if (problem == NULL) {
		problem = smb5_read_chan(&smb5_chgr, CHGR_TEMP_STATUS, &temp_status, 1);
	}
	if (problem == NULL) {
		problem = smb5_read_chan(&smb5_chgr, CHGR_JEITA_CFG, &jeita, 1);
	}
	if (problem == NULL && smb5_typec.found) {
		problem = smb5_read_chan(&smb5_typec, TYPEC_SINK_STATUS, &sink, 1);
	}
	if (problem == NULL && smb5_dcdc.found) {
		problem = smb5_read_chan(&smb5_dcdc, DCDC_AICL_ICL_STATUS, &aicl, 1);
	}
	if (problem != NULL) {
		read_failures++;
		if (read_failures == 1) {
			printf("smb5: the charger's registers cannot be read: %s\n", problem);
		}
		return;
	}
	read_failures = 0;

	memset(&regs, 0, sizeof(regs));
	regs.apsd_status = apsd[0];
	regs.apsd_result = apsd[1];
	regs.typec_sink = sink;
	regs.allow = allow;
	regs.options = options;
	regs.icl = icl;
	regs.fcc = fcc;
	regs.temp_status = temp_status;
	regs.jeita_cfg = jeita;

	temp_c = darwin_battery_temperature();
	plugged = (usbin_rt & USBIN_RT_PLUGIN) != 0;
	plan = smb5_plan_fastcharge(&regs, temp_c);
	if (!plugged) {
		plan.permit_write = false;
	}

	if (plan.permit_write) {
		struct smb5_apply_result res = smb5_apply_plan(&regs, &plan);
		bool ok = res.ok;
		bool eligible = smb5_fastcharge_eligible(regs.apsd_status, regs.apsd_result);

		if (eligible) {
			ok = smb5_icl_mode(true) && ok;
			if (res.changed && ok && smb5_misc.found && smb5_misc.write != 0) {
				(void)smb5_write_chan(&smb5_misc, MISC_AICL_CMD, MISC_RERUN_AICL);
			}
		}
		if (!ok) {
			write_failures++;
		}
		if (res.changed || (!fastcharge_active && res.ok)) {
			printf("smb5: fastcharge %s: target %u mV, ICL %u mA, FCC %u mA (APSD %#x/%#x, typec %#x, "
			    "T %d C, temp status %#x, %u writes)\n", ok ? "applied" : "write failed", plan.voltage_mv,
			    plan.icl_ma, plan.fcc_ma, (unsigned)regs.apsd_status, (unsigned)regs.apsd_result,
			    (unsigned)regs.typec_sink, temp_c, (unsigned)regs.temp_status, res.writes);
		}
		if (res.ok) {
			fastcharge_active = true;
		}
	} else if (fastcharge_active && ((regs.apsd_result & SMB5_APSD_SDP) != 0 || !plugged)) {
		bool ok = smb5_reset_safe();

		fastcharge_active = false;
		printf("smb5: %s: limits back to %u mA in, %u mA to the battery, 5 V: %s\n",
		    plugged ? "a computer's port (SDP)" : "no charger on the port", SMB5_SAFE_ICL_MA, SMB5_SAFE_FCC_MA,
		    ok ? "ok" : "write failed");
	}

	if (polls % 10 == 0) {
		printf("smb5: APSD %#x/%#x QC %#x typec sink %#x ICL %u mA FCC %u mA AICL %u mA T %d C fastcharge %s "
		    "(%u polls, %u read failures, %u write failures)\n", (unsigned)regs.apsd_status,
		    (unsigned)regs.apsd_result, (unsigned)apsd[2], (unsigned)regs.typec_sink,
		    (unsigned)regs.icl * SMB5_CURRENT_STEP_MA, (unsigned)regs.fcc * SMB5_CURRENT_STEP_MA,
		    (unsigned)aicl * SMB5_CURRENT_STEP_MA, temp_c, fastcharge_active ? "active" : "not active", polls,
		    read_failures, write_failures);
	}
	polls++;
}

static void
charger_thread(__unused void *parameter, __unused wait_result_t result)
{
	for (;;) {
		if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
			break;
		}
		__atomic_store_n(&busy, true, __ATOMIC_SEQ_CST);
		if (!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
			smb5_poll();
		}
		__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
		if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
			break;
		}
		sleep_ms(2000);
	}
	thread_terminate(current_thread());
}

void
darwin_charger_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!darwin_board_has(DARWIN_HAS_CHARGER_SMB5)) {
		return;
	}
	if (!PE_parse_boot_argn("charger", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	if (!darwin_spmi_map(&arb)) {
		printf("smb5: no PMIC arbiter this driver knows (spmi { } of the SoC file, version %#x): nothing done\n",
		    arb.version);
		return;
	}
	smb5_find(&smb5_chgr);
	smb5_find(&smb5_dcdc);
	smb5_find(&smb5_usbin);
	smb5_find(&smb5_typec);
	smb5_find(&smb5_misc);
	printf("smb5: channels chgr %d/%u dcdc %d/%u usbin %d/%u typec %d/%u misc %d/%u\n",
	    smb5_chgr.found, smb5_chgr.owner, smb5_dcdc.found, smb5_dcdc.owner, smb5_usbin.found, smb5_usbin.owner,
	    smb5_typec.found, smb5_typec.owner, smb5_misc.found, smb5_misc.owner);
	if (!smb5_writable()) {
		printf("smb5: the charger's channels (chgr, dcdc, usbin) are not all this system's to write: nothing done\n");
		return;
	}
	if (!darwin_battery_share_takeover(true)) {
		printf("smb5: the battery's shared page is not there (battery=1 and battery-uefi first): nothing done\n");
		return;
	}
	charger_active = true;
	(void)smb5_enable_charging();
	smb5_poll();
	if (kernel_thread_start(charger_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		charger_active = false;
		(void)darwin_battery_share_takeover(false);
		printf("smb5: the charger's thread could not start: the firmware keeps the charger\n");
	}
}

void
darwin_charger_quiesce(void)
{
	if (!charger_active) {
		return;
	}
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	for (unsigned i = 0; i < 100 && __atomic_load_n(&busy, __ATOMIC_SEQ_CST); i++) {
		spin_us(1000);
	}
	if (fastcharge_active) {
		bool ok = smb5_reset_safe();

		fastcharge_active = false;
		printf("smb5: at the run's end: limits back to %u mA in, %u mA to the battery, 5 V: %s\n", SMB5_SAFE_ICL_MA,
		    SMB5_SAFE_FCC_MA, ok ? "ok" : "write failed");
	}
	(void)darwin_battery_share_takeover(false);
	charger_active = false;
}
