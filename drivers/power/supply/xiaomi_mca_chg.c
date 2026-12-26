// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi MCA (bixi) main-buck charger control over ADSP PMIC GLINK.
 *
 * Uses the Xiaomi ADSP fixed-size property protocol on PMIC_GLINK_OWNER_BATTMGR
 * (0x800a) to drive only the PMIH010x main buck charger. It never touches the
 * sc8541 charge pump or hardware VTERM/ITERM/VINDPM limits. The reverse
 * wireless boost helpers below only program the ADSP reverse-boost properties
 * when explicitly called by the SC96281 TX driver.
 */
#include <linux/auxiliary_bus.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>

#define XMCA_OPCODE_READ		1
#define XMCA_OPCODE_WRITE		2

#define XMCA_DATA_LEN			256
#define XMCA_REQ_SIZE			276
#define XMCA_RESP_SIZE			280
#define XMCA_XFER_TIMEOUT		(2 * HZ)
#define XMCA_POLL_INTERVAL		(2 * HZ)
#define XMCA_POLL_INTERVAL_ONLINE	(HZ / 2)

/* PMIH010x main-buck property IDs on owner 0x800a */
#define XMCA_PROP_CHG_STATUS		0x2001
#define XMCA_PROP_ICHG			0x2005
#define XMCA_PROP_ICL			0x2008
#define XMCA_PROP_INPUT_SUSPEND	0x2019
#define XMCA_PROP_CHG_EN		0x2003
#define XMCA_PROP_VTERM			0x2007
#define XMCA_PROP_REV_BOOST_EN		0x200f
#define XMCA_PROP_REV_BOOST_MV		0x2010
#define XMCA_PROP_VBUS_UV		0x20002
#define XMCA_PROP_IBUS_UA		0x20004
#define XMCA_PROP_USB_ONLINE		0x20001
#define XMCA_PROP_USB_REAL_TYPE	0x2000c
#define XMCA_PD_PROP_CURRENT_STATE	0x2100e
#define XMCA_PD_PROP_ADAPTER_ID	0x2100f
#define XMCA_PD_PROP_USB_VID		0x21010
#define XMCA_PD_PROP_PRODUCT_VDO	0x21011
#define XMCA_PD_PROP_ADAPTER_SVID	0x21012
#define XMCA_PD_PROP_PDOS		0x21014
#define XMCA_PD_PROP_UVDM_STATE	0x21015
#define XMCA_PD_PROP_PPS_MAX_CUR	0x21016
#define XMCA_PD_PROP_PPS_APDO_MAX	0x21017
#define XMCA_PD_PROP_TYPEC_MODE	0x21018
#define XMCA_PD_PROP_CC_ORIENTATION	0x21019
#define XMCA_PD_PROP_PPS_SELECT	0x2101a
#define XMCA_PD_PROP_FIXED_VOLT	0x2101b
#define XMCA_PD_PROP_PPS_STATUS	0x2101c
#define XMCA_PD_PROP_PPS_MAX_VOLT	0x2101f
#define XMCA_PD_PROP_CC_STATUS	0x21026

/* Older modem_a ADSP firmware shifts the 0x210xx PD prop table down by 3. */
#define XMCA_PD_PROP_DELTA_LEGACY	3

#define XMCA_PD_MAX_PDOS		7
#define XMCA_PD_PDO_WORDS		3
#define XMCA_PD_PDO_BYTES	(XMCA_PD_MAX_PDOS * XMCA_PD_PDO_WORDS * sizeof(__le32))
#define XMCA_PD_PPS_STEP_MV		20
#define XMCA_PD_PPS_STEP_MA		50
#define XMCA_PD_PPS_MAX_MA		2000
#define XMCA_PD_5V_MV			5000
#define XMCA_FINISH_SOC			90 /* SC8541 CELL_SOC_MAX */

#define XMCA_VBUS_ONLINE_MIN_UV	4200000
#define XMCA_9V_VBUS_MIN_UV		8400000
#define XMCA_9V_VBUS_MAX_UV		9600000
#define XMCA_9V_TARGET_MV		9000
#define XMCA_9V_ICL_MAX_MA		1600
#define XMCA_9V_ICHG_MAX_MA		2500
#define XMCA_5V_ICL_MAX_MA		1500
#define XMCA_5V_ICHG_MAX_MA		1800
#define XMCA_JEITA_DEFAULT_MA		1500
#define XMCA_VBUS_LOG_STEP_UV		100000

struct xiaomi_mca_req {
	__le32 owner;
	__le32 type;
	__le32 opcode;
	__le32 prop_id;
	__le32 seq_num;
	u8 data[XMCA_DATA_LEN];
};

struct xiaomi_mca_resp {
	__le32 owner;
	__le32 type;
	__le32 opcode;
	__le32 prop_id;
	__le32 retcode;
	__le32 seq_num;
	u8 data[XMCA_DATA_LEN];
};

static_assert(sizeof(struct xiaomi_mca_req) == XMCA_REQ_SIZE);
static_assert(sizeof(struct xiaomi_mca_resp) == XMCA_RESP_SIZE);
static_assert(offsetof(struct xiaomi_mca_resp, data) == 24);
static_assert(XMCA_PD_PDO_BYTES == 84);

struct xiaomi_mca_status {
	u32 online;
	u32 real_type;
	u32 vbus_uv;
	u32 chg_status;
	u32 icl_ma;
	u32 vterm_mv;
};

enum xiamca_pd_9v_kind {
	XMCA_PD_9V_NONE,
	XMCA_PD_9V_FIXED,
	XMCA_PD_9V_PPS,
};

struct xiaomi_mca_chg {
	struct device *dev;
	struct pmic_glink_client *client;

	/* Serializes multi-property sequences and single transactions */
	struct mutex io_lock;
	spinlock_t rx_lock;		/* protects pending transaction state */
	struct completion done;
	u32 seq;
	bool pending;
	u32 pending_seq;
	s32 resp_ret;
	u8 resp_data[XMCA_DATA_LEN];

	struct mutex state_lock;	/* protects cached status for power_supply */
	bool service_up;
	bool dying;
	bool charging_enabled;
	bool pd_9v_tried;
	bool pd_pdos_done;
	int pd_prop_delta;		/* ADSP 0x210xx table shift: 0 or -3 */
	enum xiamca_pd_9v_kind pd_9v_kind;
	u32 pd_9v_ma;
	u32 pps_min_mv;
	u32 pps_max_mv;
	u32 pps_max_ma;
	bool buck_held;
	bool finish_5v;
	u32 jeita_ichg_ma;
	bool logged_once;
	struct xiaomi_mca_status st;
	struct xiaomi_mca_status last_st;

	struct delayed_work poll_work;
	struct work_struct event_work;
	struct notifier_block psy_nb;
	struct power_supply *psy;
};

/* Map a HyperOS 4 PD prop ID to the active ADSP firmware's 0x210xx table. */
static inline u32 xiamca_pd_prop(const struct xiaomi_mca_chg *ctx, u32 base)
{
	return (u32)((int)base + ctx->pd_prop_delta);
}

static DEFINE_MUTEX(xiamca_global_lock);
static struct xiaomi_mca_chg *xiamca_active;

/* Exported coordination API for the Rust sc8541 charge-pump driver. */
int xiamca_pps_get_status(u32 *pps_min_mv, u32 *pps_max_mv, u32 *pps_max_ma,
			  u32 *vbus_uv, int *t_min, int *t_max) __visible;
int xiamca_pps_select(u32 mv, u32 ma) __visible;
int xiamca_buck_hold(bool hold) __visible;
int xiamca_read_cells(u32 *vbat_min_mv, u32 *vbat_max_mv, int *soc_max) __visible;
int xiaomi_mca_set_rev_boost_mv(u32 mv) __visible;
int xiaomi_mca_set_rev_boost_enable(bool enable) __visible;
int xiaomi_mca_read_cell_temp(int *t_min, int *t_max) __visible;
bool xiaomi_mca_is_usb_online(void) __visible;

static bool readonly_probe;
module_param(readonly_probe, bool, 0444);
MODULE_PARM_DESC(readonly_probe,
		 "Only read and log charger properties; never write any property");

static unsigned int max_icl_ma = 1500;
module_param(max_icl_ma, uint, 0444);
MODULE_PARM_DESC(max_icl_ma, "5V input current limit in mA (clamped to 500..2000)");

static unsigned int max_ichg_ma = 1500;
module_param(max_ichg_ma, uint, 0444);
MODULE_PARM_DESC(max_ichg_ma, "5V charge current limit in mA (clamped to 500..2500)");

static bool enable_9v_pd = true;
module_param(enable_9v_pd, bool, 0444);
MODULE_PARM_DESC(enable_9v_pd, "Allow safe 9V PD/PPS negotiation (default: true)");

static bool test_fixed_9v;
module_param(test_fixed_9v, bool, 0444);
MODULE_PARM_DESC(test_fixed_9v, "Test 0x2101b=9000 fixed 9V request for real_type 10/11/12");

/* Caller must hold ctx->io_lock. */
static int xiamca_xfer_locked(struct xiaomi_mca_chg *ctx, u32 prop_id,
			      u32 opcode, const void *wbuf, void *rbuf,
			      u32 len)
{
	struct xiaomi_mca_req req = {};
	u32 seq = ++ctx->seq;
	unsigned long flags;
	unsigned long left;
	int ret, rret;

	memset(&req, 0, sizeof(req));
	req.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR);
	req.type = cpu_to_le32(PMIC_GLINK_REQ_RESP);
	req.opcode = cpu_to_le32(opcode);
	req.prop_id = cpu_to_le32(prop_id);
	req.seq_num = cpu_to_le32(seq);
	if (wbuf && len)
		memcpy(req.data, wbuf, min_t(u32, len, XMCA_DATA_LEN));

	reinit_completion(&ctx->done);
	spin_lock_irqsave(&ctx->rx_lock, flags);
	ctx->pending_seq = seq;
	ctx->pending = true;
	spin_unlock_irqrestore(&ctx->rx_lock, flags);

	ret = pmic_glink_send(ctx->client, &req, sizeof(req));
	if (ret)
		goto out_clear;

	left = wait_for_completion_timeout(&ctx->done, XMCA_XFER_TIMEOUT);

	spin_lock_irqsave(&ctx->rx_lock, flags);
	rret = ctx->resp_ret;
	if (left && !rret && rbuf && len)
		memcpy(rbuf, ctx->resp_data, min_t(u32, len, XMCA_DATA_LEN));
	ctx->pending = false;
	spin_unlock_irqrestore(&ctx->rx_lock, flags);

	if (!left)
		return -ETIMEDOUT;

	return rret;

out_clear:
	spin_lock_irqsave(&ctx->rx_lock, flags);
	ctx->pending = false;
	spin_unlock_irqrestore(&ctx->rx_lock, flags);
	return ret;
}

/* Caller must hold ctx->io_lock. */
static int xiamca_read_u32_locked(struct xiaomi_mca_chg *ctx, u32 prop_id,
				  u32 *val)
{
	__le32 le;
	int ret;

	ret = xiamca_xfer_locked(ctx, prop_id, XMCA_OPCODE_READ, NULL, &le,
				 sizeof(le));
	if (ret)
		return ret;

	*val = le32_to_cpu(le);
	return 0;
}

/*
 * Best-effort diagnostic read: a failed read returns 0xffffffff so the
 * caller can keep going and still print every PD state field.
 */
static u32 xiamca_read_u32_or_ffff_locked(struct xiaomi_mca_chg *ctx,
					  u32 prop_id)
{
	u32 val = U32_MAX;

	xiamca_read_u32_locked(ctx, prop_id, &val);
	return val;
}

/* Caller must hold ctx->io_lock. */
static int xiamca_write_u32_locked(struct xiaomi_mca_chg *ctx, u32 prop_id,
				   u32 val)
{
	__le32 le = cpu_to_le32(val);

	return xiamca_xfer_locked(ctx, prop_id, XMCA_OPCODE_WRITE, &le, NULL,
				  sizeof(le));
}

/* Caller must hold ctx->io_lock. */
static int xiamca_write_u8_locked(struct xiaomi_mca_chg *ctx, u32 prop_id,
				  u8 val)
{
	return xiamca_xfer_locked(ctx, prop_id, XMCA_OPCODE_WRITE, &val, NULL,
				  sizeof(val));
}

/*
 * Read a raw property payload.  The 280-byte (XMCA_RESP_SIZE) response
 * frame has a 24-byte header; xiamca_glink_cb() has already copied the payload
 * from offset 24, and here min(len, XMCA_DATA_LEN) bytes are returned.
 */
static int xiamca_read_raw(struct xiaomi_mca_chg *ctx, u32 prop_id, void *buf,
			   u32 len)
{
	if (len > XMCA_DATA_LEN)
		len = XMCA_DATA_LEN;

	return xiamca_xfer_locked(ctx, prop_id, XMCA_OPCODE_READ, NULL, buf,
				  len);
}

/* cb runs inside pmic_glink under spin_lock_irqsave(&pg->client_lock). */
static void xiamca_glink_cb(const void *data, size_t len, void *priv)
{
	const struct xiaomi_mca_resp *resp = data;
	struct xiaomi_mca_chg *ctx = priv;
	unsigned long flags;
	u32 type;

	if (len != XMCA_RESP_SIZE)
		return;

	type = le32_to_cpu(resp->type);
	if (type != PMIC_GLINK_REQ_RESP)
		return;

	spin_lock_irqsave(&ctx->rx_lock, flags);
	if (!ctx->dying && ctx->pending &&
	    le32_to_cpu(resp->seq_num) == ctx->pending_seq) {
		ctx->resp_ret = (s32)le32_to_cpu(resp->retcode);
		memcpy(ctx->resp_data, resp->data, XMCA_DATA_LEN);
		spin_unlock_irqrestore(&ctx->rx_lock, flags);
		complete(&ctx->done);
		return;
	}
	spin_unlock_irqrestore(&ctx->rx_lock, flags);
}

static bool xiamca_is_pd_type(u32 real_type)
{
	return real_type >= 10 && real_type <= 12;
}

static bool xiamca_vbus_is_9v(u32 vbus_uv)
{
	return vbus_uv >= XMCA_9V_VBUS_MIN_UV && vbus_uv <= XMCA_9V_VBUS_MAX_UV;
}

/*
 * Read both bq27z561 fuel-gauge cell temperatures (0.1 C) and collapse them
 * to the coldest and hottest reading for the most conservative JEITA limit.
 */
static int xiamca_read_cell_temp(int *t_min, int *t_max)
{
	static const char * const names[] = {
		"bq27z561-0",
		"bq27z561-1",
	};
	int lo = 0, hi = 0;
	bool got = false;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct power_supply *psy;
		union power_supply_propval val;
		int ret;

		psy = power_supply_get_by_name(names[i]);
		if (!psy)
			continue;

		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP,
						&val);
		power_supply_put(psy);
		if (ret)
			continue;

		if (!got) {
			lo = val.intval;
			hi = val.intval;
			got = true;
		} else {
			lo = min(lo, val.intval);
			hi = max(hi, val.intval);
		}
	}

	if (!got)
		return -ENODATA;

	*t_min = lo;
	*t_max = hi;
	return 0;
}

/* Map stock mca_buckchg_jeita thresholds (0.1 C) to a charge-current limit. */
static u32 xiamca_jeita_ichg_limit(int t_min, int t_max)
{
	u32 limit = U32_MAX;

	if (t_min < -90 || t_max >= 550)
		return 0;

	if (t_min < 30)
		limit = min(limit, 660u);
	else if (t_min < 80)
		limit = min(limit, 1434u);
	else if (t_min < 130)
		limit = min(limit, 2374u);

	if (t_max >= 480)
		limit = min(limit, 1500u);

	return limit;
}

static u32 xiamca_jeita_limit_ma(struct xiaomi_mca_chg *ctx, int *t_min,
				 int *t_max)
{
	int ret;

	ret = xiamca_read_cell_temp(t_min, t_max);
	if (ret) {
		dev_warn_ratelimited(ctx->dev,
				     "failed to read cell temperature: %d; use %u mA default\n",
				     ret, XMCA_JEITA_DEFAULT_MA);
		return XMCA_JEITA_DEFAULT_MA;
	}

	return xiamca_jeita_ichg_limit(*t_min, *t_max);
}

/*
 * Read the 0x21014 PDO list (7 x 3 x __le32 = 84 bytes), the adapter SVID
 * (0x21012) and the PPS capabilities (0x21017/0x21016); prefer a 9V-capable
 * PPS APDO, falling back to a 9V Fixed PDO when no PPS option exists.  Only
 * PDOs with max_mv > 0 && max_ma > 0 are logged.
 *
 * Older modem_a ADSP firmware shifts the whole 0x210xx PD table down by 3
 * (PDO list at 0x21011 instead of 0x21014); probe that table once when the
 * default 0x21014 read yields no valid PDO and remember the delta.
 */
static bool xiamca_pdo_is_valid(const __le32 *raw)
{
	u32 min_mv = le32_to_cpu(raw[0]);
	u32 max_mv = le32_to_cpu(raw[1]);
	u32 max_ma = le32_to_cpu(raw[2]);

	return min_mv >= 3000 && min_mv <= 25000 &&
	       max_mv >= 3000 && max_mv <= 25000 &&
	       max_ma >= 100 && max_ma <= 10000;
}

static void xiamca_read_pdos_locked(struct xiaomi_mca_chg *ctx, u32 real_type)
{
	__le32 raw[XMCA_PD_MAX_PDOS * XMCA_PD_PDO_WORDS] = {};
	u32 svid = 0, pps_apdo_max = 0, pps_max_cur = 0, pps_max_volt = 0;
	u32 pe_state, typec_mode, cc_orient, cc_status, uvdm, ibus;
	u32 adapter_id, usb_vid, product_vdo, pps_status;
	unsigned int i;
	int ret;

	ctx->pd_9v_kind = XMCA_PD_9V_NONE;
	ctx->pd_9v_ma = 0;
	ctx->pps_min_mv = 0;
	ctx->pps_max_mv = 0;
	ctx->pps_max_ma = 0;

	ret = xiamca_read_raw(ctx, XMCA_PD_PROP_PDOS, raw, sizeof(raw));
	if (ret || !xiamca_pdo_is_valid(raw)) {
		__le32 legacy[XMCA_PD_MAX_PDOS * XMCA_PD_PDO_WORDS] = {};
		int lret;

		lret = xiamca_read_raw(ctx,
				       XMCA_PD_PROP_PDOS - XMCA_PD_PROP_DELTA_LEGACY,
				       legacy, sizeof(legacy));
		if (!lret && le32_to_cpu(legacy[0]) == XMCA_PD_5V_MV &&
		    le32_to_cpu(legacy[2]) > 0) {
			ctx->pd_prop_delta = -XMCA_PD_PROP_DELTA_LEGACY;
			memcpy(raw, legacy, sizeof(raw));
			ret = 0;
			dev_info(ctx->dev,
				 "detected legacy ADSP PD prop table (delta=%d)\n",
				 ctx->pd_prop_delta);
		}
	}
	if (ret) {
		dev_warn_ratelimited(ctx->dev, "failed to read PD PDO list: %d\n",
				     ret);
	} else {
		for (i = 0; i < XMCA_PD_MAX_PDOS; i++) {
			u32 min_mv = le32_to_cpu(raw[i * XMCA_PD_PDO_WORDS]);
			u32 max_mv = le32_to_cpu(raw[i * XMCA_PD_PDO_WORDS + 1]);
			u32 max_ma = le32_to_cpu(raw[i * XMCA_PD_PDO_WORDS + 2]);

			if (!max_mv || !max_ma)
				continue;

			dev_info(ctx->dev, "PDO[%u]: %u..%u mV, %u mA\n",
				 i, min_mv, max_mv, max_ma);

			if (min_mv < max_mv &&
			    min_mv <= XMCA_9V_TARGET_MV &&
			    max_mv >= XMCA_9V_TARGET_MV) {
				if (ctx->pd_9v_kind != XMCA_PD_9V_PPS ||
				    max_ma > ctx->pd_9v_ma) {
					ctx->pd_9v_kind = XMCA_PD_9V_PPS;
					ctx->pd_9v_ma = max_ma;
				}
			} else if (ctx->pd_9v_kind == XMCA_PD_9V_NONE &&
				   min_mv == XMCA_9V_TARGET_MV &&
				   max_mv == XMCA_9V_TARGET_MV) {
				ctx->pd_9v_kind = XMCA_PD_9V_FIXED;
				ctx->pd_9v_ma = max_ma;
			}
			if (min_mv <= 5500 && max_mv >= 9000 &&
			    max_mv > min_mv && max_ma >= 2000) {
				u32 pps_power = max_mv * max_ma;

				if (pps_power > ctx->pps_max_mv * ctx->pps_max_ma) {
					ctx->pps_min_mv = min_mv;
					ctx->pps_max_mv = max_mv;
					ctx->pps_max_ma = max_ma;
				}
			}
		}
	}

	dev_info(ctx->dev,
		 "PD raw %#x[0..8]: %08x %08x %08x | %08x %08x %08x | %08x %08x %08x\n",
		 xiamca_pd_prop(ctx, XMCA_PD_PROP_PDOS),
		 le32_to_cpu(raw[0]), le32_to_cpu(raw[1]), le32_to_cpu(raw[2]),
		 le32_to_cpu(raw[3]), le32_to_cpu(raw[4]), le32_to_cpu(raw[5]),
		 le32_to_cpu(raw[6]), le32_to_cpu(raw[7]), le32_to_cpu(raw[8]));

	ret = xiamca_read_u32_locked(ctx,
				     xiamca_pd_prop(ctx, XMCA_PD_PROP_ADAPTER_SVID),
				     &svid);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx,
					     xiamca_pd_prop(ctx, XMCA_PD_PROP_PPS_APDO_MAX),
					     &pps_apdo_max);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx,
					     xiamca_pd_prop(ctx, XMCA_PD_PROP_PPS_MAX_CUR),
					     &pps_max_cur);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx,
					     xiamca_pd_prop(ctx, XMCA_PD_PROP_PPS_MAX_VOLT),
					     &pps_max_volt);
	if (ret)
		dev_warn_ratelimited(ctx->dev, "failed to read PD info: %d\n",
				     ret);
	else
		dev_info(ctx->dev,
			 "PD info: svid=0x%04x pps_apdo_max=%u pps_max_cur=%u mA pps_max_volt=%u mV\n",
			 svid, pps_apdo_max, pps_max_cur, pps_max_volt);

	pe_state = xiamca_read_u32_or_ffff_locked(ctx,
						  xiamca_pd_prop(ctx, XMCA_PD_PROP_CURRENT_STATE));
	typec_mode = xiamca_read_u32_or_ffff_locked(ctx,
						    xiamca_pd_prop(ctx, XMCA_PD_PROP_TYPEC_MODE));
	cc_orient = xiamca_read_u32_or_ffff_locked(ctx,
						   xiamca_pd_prop(ctx,
								  XMCA_PD_PROP_CC_ORIENTATION));
	cc_status = xiamca_read_u32_or_ffff_locked(ctx,
						   xiamca_pd_prop(ctx, XMCA_PD_PROP_CC_STATUS));
	uvdm = xiamca_read_u32_or_ffff_locked(ctx,
					      xiamca_pd_prop(ctx, XMCA_PD_PROP_UVDM_STATE));
	ibus = xiamca_read_u32_or_ffff_locked(ctx, XMCA_PROP_IBUS_UA);
	dev_info(ctx->dev,
		 "PD state: pe_state=%u typec_mode=%u cc_orient=%u cc_status=%u uvdm=%u ibus=%u\n",
		 pe_state, typec_mode, cc_orient, cc_status, uvdm, ibus);

	adapter_id = xiamca_read_u32_or_ffff_locked(ctx,
						    xiamca_pd_prop(ctx, XMCA_PD_PROP_ADAPTER_ID));
	usb_vid = xiamca_read_u32_or_ffff_locked(ctx,
						 xiamca_pd_prop(ctx, XMCA_PD_PROP_USB_VID));
	product_vdo = xiamca_read_u32_or_ffff_locked(ctx,
						     xiamca_pd_prop(ctx, XMCA_PD_PROP_PRODUCT_VDO));
	pps_status = xiamca_read_u32_or_ffff_locked(ctx,
						    xiamca_pd_prop(ctx, XMCA_PD_PROP_PPS_STATUS));
	dev_info(ctx->dev,
		 "PD ids: adapter_id=0x%08x vid=0x%08x vdo=0x%08x pps_status=0x%08x\n",
		 adapter_id, usb_vid, product_vdo, pps_status);

	if (ctx->pd_9v_kind == XMCA_PD_9V_NONE &&
	    (real_type == 11 || real_type == 12 || pps_max_cur >= 1000)) {
		ctx->pd_9v_kind = XMCA_PD_9V_PPS;
		ctx->pd_9v_ma = (pps_max_cur >= 1000 && pps_max_cur <= 6000) ?
				pps_max_cur : 2000;
	}
}

static void xiamca_log_status(struct xiaomi_mca_chg *ctx,
			      const struct xiaomi_mca_status *cur)
{
	bool changed = !ctx->logged_once ||
		       cur->online != ctx->last_st.online ||
		       cur->real_type != ctx->last_st.real_type ||
		       cur->chg_status != ctx->last_st.chg_status ||
		       cur->icl_ma != ctx->last_st.icl_ma ||
		       cur->vterm_mv != ctx->last_st.vterm_mv ||
		       (cur->vbus_uv > ctx->last_st.vbus_uv ?
			cur->vbus_uv - ctx->last_st.vbus_uv :
			ctx->last_st.vbus_uv - cur->vbus_uv) >= XMCA_VBUS_LOG_STEP_UV;

	if (!changed)
		return;

	dev_info(ctx->dev,
		 "mca status: online=%u real_type=%u vbus=%u uV chg_status=%u icl=%u mA vterm=%u mV\n",
		 cur->online, cur->real_type, cur->vbus_uv, cur->chg_status,
		 cur->icl_ma, cur->vterm_mv);
	ctx->last_st = *cur;
	ctx->logged_once = true;
}

static int xiamca_disable_main_chg_locked(struct xiaomi_mca_chg *ctx)
{
	int ret;

	if (readonly_probe)
		return 0;

	ret = xiamca_write_u8_locked(ctx, XMCA_PROP_CHG_EN, 0);
	if (ret)
		dev_err(ctx->dev, "failed to disable main charger: %d\n", ret);

	return ret;
}

/* Caller must hold ctx->io_lock. */
static int xiamca_apply_charging_locked(struct xiaomi_mca_chg *ctx, u32 icl_ma,
					u32 ichg_ma)
{
	struct {
		u32 prop;
		u8 is_u8;
		u32 val;
	} steps[] = {
		{ XMCA_PROP_INPUT_SUSPEND, 1, 0 },
		{ XMCA_PROP_ICL, 0, icl_ma },
		{ XMCA_PROP_ICHG, 0, ichg_ma },
		{ XMCA_PROP_CHG_EN, 1, 1 },
	};
	int ret;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		if (steps[i].is_u8)
			ret = xiamca_write_u8_locked(ctx, steps[i].prop,
						     steps[i].val);
		else
			ret = xiamca_write_u32_locked(ctx, steps[i].prop,
						      steps[i].val);
		if (ret) {
			dev_err(ctx->dev,
				"charge enable step %d (prop %#x) failed: %d; disabling main charger\n",
				i + 1, steps[i].prop, ret);
			xiamca_disable_main_chg_locked(ctx);
			return ret;
		}
	}

	return 0;
}

static void xiamca_sync(struct xiaomi_mca_chg *ctx)
{
	struct xiaomi_mca_status cur = {};
	bool online_ok;
	bool prev_online_ok;
	bool notify_psy = false;
	bool service_up;
	u32 icl_ma, ichg_ma;
	u32 jeita_ma;
	int t_min = 0, t_max = 0;
	int ret;

	mutex_lock(&ctx->io_lock);
	service_up = READ_ONCE(ctx->service_up) && !READ_ONCE(ctx->dying);
	if (!service_up)
		goto out_unlock;

	ret = xiamca_read_u32_locked(ctx, XMCA_PROP_USB_ONLINE, &cur.online);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx, XMCA_PROP_USB_REAL_TYPE,
					     &cur.real_type);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx, XMCA_PROP_VBUS_UV,
					     &cur.vbus_uv);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx, XMCA_PROP_CHG_STATUS,
					     &cur.chg_status);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx, XMCA_PROP_ICL, &cur.icl_ma);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx, XMCA_PROP_VTERM, &cur.vterm_mv);
	if (ret) {
		dev_warn_ratelimited(ctx->dev, "failed to read charger status: %d\n",
				     ret);
		goto out_unlock;
	}

	prev_online_ok = ctx->last_st.online &&
			 ctx->last_st.vbus_uv >= XMCA_VBUS_ONLINE_MIN_UV;
	online_ok = cur.online && cur.vbus_uv >= XMCA_VBUS_ONLINE_MIN_UV;
	notify_psy = !ctx->logged_once ||
		     cur.online != ctx->last_st.online ||
		     online_ok != prev_online_ok ||
		     cur.real_type != ctx->last_st.real_type ||
		     cur.chg_status != ctx->last_st.chg_status;

	mutex_lock(&ctx->state_lock);
	ctx->st = cur;
	mutex_unlock(&ctx->state_lock);
	xiamca_log_status(ctx, &cur);

	if (!cur.online)
		ctx->finish_5v = false;
	if (!online_ok) {
		ctx->pd_9v_tried = false;
		ctx->pd_pdos_done = false;
		ctx->pd_9v_kind = XMCA_PD_9V_NONE;
		ctx->pd_9v_ma = 0;
		ctx->pd_prop_delta = 0;
		ctx->pps_min_mv = 0;
		ctx->pps_max_mv = 0;
		ctx->pps_max_ma = 0;
		ctx->buck_held = false;
	}

	if (cur.online && xiamca_is_pd_type(cur.real_type) &&
	    !ctx->pd_pdos_done) {
		ctx->pd_pdos_done = true;
		xiamca_read_pdos_locked(ctx, cur.real_type);
	}

	if (readonly_probe)
		goto out_unlock;

	if (!online_ok) {
		if (ctx->charging_enabled) {
			ctx->charging_enabled = false;
			xiamca_disable_main_chg_locked(ctx);
		}
		goto out_unlock;
	}

	/*
	 * While the Rust sc8541 state machine holds the main buck, skip every
	 * buck control write (0x2019/0x2008/0x2005/0x2003 and 0x2101b/PPS).
	 */
	if (ctx->buck_held)
		goto out_unlock;

	jeita_ma = xiamca_jeita_limit_ma(ctx, &t_min, &t_max);
	if (ctx->jeita_ichg_ma != jeita_ma) {
		if (jeita_ma == U32_MAX)
			dev_info(ctx->dev, "JEITA normal (t_min=%d t_max=%d)\n",
				 t_min, t_max);
		else
			dev_info(ctx->dev,
				 "JEITA charge limit: %u mA (t_min=%d t_max=%d)\n",
				 jeita_ma, t_min, t_max);
		ctx->jeita_ichg_ma = jeita_ma;
	}
	if (!jeita_ma) {
		dev_warn_ratelimited(ctx->dev,
				     "JEITA: cell temperature out of range; charging disabled\n");
		ctx->charging_enabled = false;
		xiamca_disable_main_chg_locked(ctx);
		goto out_unlock;
	}

	icl_ma = min(max_icl_ma, XMCA_5V_ICL_MAX_MA);
	ichg_ma = min(max_ichg_ma, XMCA_5V_ICHG_MAX_MA);
	ichg_ma = min(ichg_ma, jeita_ma);

	if (!ctx->finish_5v && enable_9v_pd && xiamca_is_pd_type(cur.real_type) &&
	    xiamca_vbus_is_9v(cur.vbus_uv) &&
	    ctx->pd_9v_kind != XMCA_PD_9V_NONE) {
		icl_ma = min(ctx->pd_9v_ma, XMCA_9V_ICL_MAX_MA);
		ichg_ma = min(jeita_ma, XMCA_9V_ICHG_MAX_MA);
	}

	ret = xiamca_apply_charging_locked(ctx, icl_ma, ichg_ma);
	if (ret) {
		ctx->charging_enabled = false;
		goto out_unlock;
	}

	ctx->charging_enabled = true;
	mutex_lock(&ctx->state_lock);
	ctx->st.icl_ma = icl_ma;
	mutex_unlock(&ctx->state_lock);

	/* Skip both initial PD selection and the PPS keepalive after handoff. */
	if (ctx->finish_5v)
		goto out_unlock;

	/*
	 * Request the 9V PDO described by the PDO list once per plug session;
	 * the next poll applies 9V current limits only after VBUS is measured
	 * at 9V.
	 */
	if (enable_9v_pd && xiamca_is_pd_type(cur.real_type) &&
	    !xiamca_vbus_is_9v(cur.vbus_uv) && !ctx->pd_9v_tried &&
	    (test_fixed_9v || ctx->pd_9v_kind != XMCA_PD_9V_NONE)) {
		ctx->pd_9v_tried = true;
		if (test_fixed_9v) {
			ret = xiamca_write_u32_locked(ctx,
						      xiamca_pd_prop(ctx, XMCA_PD_PROP_FIXED_VOLT),
						      XMCA_9V_TARGET_MV);
			dev_info(ctx->dev,
				 "test_fixed_9v: %#x=%u ret=%d\n",
				 xiamca_pd_prop(ctx, XMCA_PD_PROP_FIXED_VOLT),
				 XMCA_9V_TARGET_MV, ret);
		} else if (ctx->pd_9v_kind == XMCA_PD_9V_FIXED) {
			ret = xiamca_write_u32_locked(ctx,
						      xiamca_pd_prop(ctx, XMCA_PD_PROP_FIXED_VOLT),
						      XMCA_9V_TARGET_MV);
			if (ret)
				dev_warn(ctx->dev,
					 "failed to request 9V fixed PD PDO: %d\n",
					 ret);
			else
				dev_info(ctx->dev,
					 "requested 9V fixed PD PDO (%u mV)\n",
					 XMCA_9V_TARGET_MV);
		} else {
			u32 pps_ma = min_t(u32, ctx->pd_9v_ma,
					   XMCA_PD_PPS_MAX_MA);
			u32 sel = ((XMCA_9V_TARGET_MV / XMCA_PD_PPS_STEP_MV) << 16) |
				  (pps_ma / XMCA_PD_PPS_STEP_MA);

			ret = xiamca_write_u32_locked(ctx,
						      xiamca_pd_prop(ctx, XMCA_PD_PROP_PPS_SELECT),
						      sel);
			if (ret)
				dev_warn(ctx->dev,
					 "failed to select 9V PPS APDO: %d\n",
					 ret);
			else
				dev_info(ctx->dev,
					 "selected 9V PPS APDO (%u mV, %u mA)\n",
					 XMCA_9V_TARGET_MV, pps_ma);
		}
	} else if (enable_9v_pd && xiamca_is_pd_type(cur.real_type) &&
		   !test_fixed_9v && ctx->pd_9v_kind == XMCA_PD_9V_PPS) {
		u32 pps_ma = min_t(u32, ctx->pd_9v_ma, XMCA_PD_PPS_MAX_MA);
		u32 sel = ((XMCA_9V_TARGET_MV / XMCA_PD_PPS_STEP_MV) << 16) |
			  (pps_ma / XMCA_PD_PPS_STEP_MA);

		/* PPS contracts require a keepalive request at least every 5-10 s. */
		ret = xiamca_write_u32_locked(ctx,
					      xiamca_pd_prop(ctx, XMCA_PD_PROP_PPS_SELECT),
					      sel);
		if (ret)
			dev_warn_ratelimited(ctx->dev,
					     "failed to refresh 9V PPS APDO: %d\n",
					     ret);
	}

out_unlock:
	mutex_unlock(&ctx->io_lock);
	if (notify_psy && ctx->psy)
		power_supply_changed(ctx->psy);
}

/*
 * Acquire xiamca_global_lock and the active instance's io_lock.  Returns the
 * active instance, or an ERR_PTR(-ENODEV) when no instance is registered or
 * the ADSP service is not usable.
 */
static struct xiaomi_mca_chg *xiamca_lock_active(void)
{
	struct xiaomi_mca_chg *ctx;

	mutex_lock(&xiamca_global_lock);
	ctx = xiamca_active;
	if (!ctx) {
		mutex_unlock(&xiamca_global_lock);
		return ERR_PTR(-ENODEV);
	}

	mutex_lock(&ctx->io_lock);
	if (!READ_ONCE(ctx->service_up) || READ_ONCE(ctx->dying)) {
		mutex_unlock(&ctx->io_lock);
		mutex_unlock(&xiamca_global_lock);
		return ERR_PTR(-ENODEV);
	}

	return ctx;
}

static void xiamca_unlock_active(struct xiaomi_mca_chg *ctx)
{
	mutex_unlock(&ctx->io_lock);
	mutex_unlock(&xiamca_global_lock);
}

/*
 * Report the cached PPS APDO range and cell temperatures for the Rust sc8541
 * state machine.  Returns -EAGAIN until a PPS APDO is available and VBUS is
 * online.
 */
int xiamca_pps_get_status(u32 *pps_min_mv, u32 *pps_max_mv, u32 *pps_max_ma,
			  u32 *vbus_uv, int *t_min, int *t_max)
{
	struct xiaomi_mca_chg *ctx;
	u32 online = 0, vbus = 0;
	int ret;

	if (!pps_min_mv || !pps_max_mv || !pps_max_ma || !vbus_uv || !t_min ||
	    !t_max)
		return -EINVAL;

	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = xiamca_read_u32_locked(ctx, XMCA_PROP_USB_ONLINE, &online);
	if (!ret)
		ret = xiamca_read_u32_locked(ctx, XMCA_PROP_VBUS_UV, &vbus);
	if (ret || !online || vbus < XMCA_VBUS_ONLINE_MIN_UV ||
	    ctx->finish_5v || ctx->pps_max_mv < 9000) {
		ret = -EAGAIN;
		goto out;
	}

	ret = xiamca_read_cell_temp(t_min, t_max);
	if (ret) {
		ret = -EAGAIN;
		goto out;
	}

	*pps_min_mv = ctx->pps_min_mv;
	*pps_max_mv = ctx->pps_max_mv;
	*pps_max_ma = ctx->pps_max_ma;
	*vbus_uv = vbus;
	ret = 0;

out:
	xiamca_unlock_active(ctx);
	return ret;
}
EXPORT_SYMBOL_GPL(xiamca_pps_get_status);

/*
 * Request a PPS voltage/current pair; the input is clamped to the safe range.
 */
int xiamca_pps_select(u32 mv, u32 ma)
{
	struct xiaomi_mca_chg *ctx;
	u32 sel;
	int ret;

	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	mv = clamp(mv, 5000u, 10800u);
	ma = clamp(ma, 1000u, 5000u);
	if (readonly_probe) {
		ret = 0;
		goto out;
	}

	sel = ((mv / XMCA_PD_PPS_STEP_MV) << 16) |
	      (ma / XMCA_PD_PPS_STEP_MA);
	ret = xiamca_write_u32_locked(ctx,
				      xiamca_pd_prop(ctx, XMCA_PD_PROP_PPS_SELECT),
				      sel);
out:
	xiamca_unlock_active(ctx);
	return ret;
}
EXPORT_SYMBOL_GPL(xiamca_pps_select);

/*
 * Hold/release the main buck: while held, xiamca_sync() leaves the buck
 * properties to the Rust sc8541 state machine.
 */
int xiamca_buck_hold(bool hold)
{
	struct xiaomi_mca_chg *ctx;
	int ret, ret2;

	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	if (hold) {
		if (ctx->finish_5v) {
			ret = -EAGAIN;
			goto out;
		}
		ret = xiamca_write_u8_locked(ctx, XMCA_PROP_INPUT_SUSPEND, 1);
		if (!ret)
			ret = xiamca_write_u32_locked(ctx, XMCA_PROP_ICL, 0);
		if (!ret)
			ctx->buck_held = true;
		goto out;
	}

	ctx->buck_held = false;
	ctx->pd_9v_tried = false;
	ret = xiamca_write_u32_locked(ctx,
				      xiamca_pd_prop(ctx, XMCA_PD_PROP_FIXED_VOLT),
				      XMCA_PD_5V_MV);
	if (ret)
		dev_warn(ctx->dev, "failed to request 5V fixed PD PDO: %d\n",
			 ret);
	ret2 = xiamca_write_u8_locked(ctx, XMCA_PROP_INPUT_SUSPEND, 0);
	if (ret2 && !ret)
		ret = ret2;
	queue_work(system_long_wq, &ctx->event_work);
out:
	xiamca_unlock_active(ctx);
	return ret;
}
EXPORT_SYMBOL_GPL(xiamca_buck_hold);

/*
 * Read both fuel-gauge cell voltages (mV) and the highest state of charge (%)
 * for the Rust sc8541 state machine.
 */
int xiamca_read_cells(u32 *vbat_min_mv, u32 *vbat_max_mv, int *soc_max)
{
	static const char * const names[] = {
		"bq27z561-0",
		"bq27z561-1",
	};
	struct xiaomi_mca_chg *ctx;
	u32 vmin = U32_MAX, vmax = 0;
	int soc_max_val = 0;
	bool got = false;
	unsigned int i;
	int ret = 0;

	if (!vbat_min_mv || !vbat_max_mv || !soc_max)
		return -EINVAL;

	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct power_supply *psy;
		union power_supply_propval vval = {}, cval = {};
		u32 mv;

		psy = power_supply_get_by_name(names[i]);
		if (!psy)
			continue;

		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
						&vval);
		if (!ret)
			ret = power_supply_get_property(psy,
							POWER_SUPPLY_PROP_CAPACITY,
							&cval);
		power_supply_put(psy);
		if (ret || vval.intval <= 0)
			continue;

		mv = (u32)vval.intval / 1000;
		if (!got) {
			vmin = mv;
			vmax = mv;
			soc_max_val = cval.intval;
			got = true;
		} else {
			vmin = min(vmin, mv);
			vmax = max(vmax, mv);
			soc_max_val = max(soc_max_val, cval.intval);
		}
	}

	if (!got) {
		ret = -ENODEV;
		goto out;
	}

	*vbat_min_mv = vmin;
	*vbat_max_mv = vmax;
	*soc_max = soc_max_val;
	/* Use the same sample as SC8541, even if SOC bounces on release.
	 * Never change the active pump contract here. buck_hold(false)
	 * requests 5 V after the pump has stopped.
	 */
	if (ctx->buck_held && soc_max_val >= XMCA_FINISH_SOC && !ctx->finish_5v) {
		ctx->finish_5v = true;
		dev_info(ctx->dev, "SOC %d%%: inhibit 9V after pump release until unplug\n",
			 soc_max_val);
	}
	ret = 0;
out:
	xiamca_unlock_active(ctx);
	return ret;
}
EXPORT_SYMBOL_GPL(xiamca_read_cells);

/*
 * Reverse wireless charging boost coordination for the Rust SC96281 TX
 * driver.  These helpers only program the main PMIC reverse-boost properties
 * (the same ADSP GLINK channel the vendor revchg driver uses); they never
 * alter the existing VTERM/ITERM/VINDPM or 9V PPS fast-charge logic.
 */
int xiaomi_mca_set_rev_boost_mv(u32 mv)
{
	struct xiaomi_mca_chg *ctx;
	int ret;

	mv = clamp(mv, 5000u, 9000u);
	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	if (readonly_probe) {
		ret = 0;
		goto out;
	}

	ret = xiamca_write_u32_locked(ctx, XMCA_PROP_REV_BOOST_MV, mv);
	if (ret)
		dev_warn(ctx->dev, "failed to set reverse boost %u mV: %d\n",
			 mv, ret);
	else
		dev_info(ctx->dev, "reverse boost voltage set to %u mV\n", mv);

out:
	xiamca_unlock_active(ctx);
	return ret;
}
EXPORT_SYMBOL_GPL(xiaomi_mca_set_rev_boost_mv);

int xiaomi_mca_set_rev_boost_enable(bool enable)
{
	struct xiaomi_mca_chg *ctx;
	u32 val = enable ? 0x20001u : 0x20000u;
	int ret;

	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	if (readonly_probe) {
		ret = 0;
		goto out;
	}

	ret = xiamca_write_u32_locked(ctx, XMCA_PROP_REV_BOOST_EN, val);
	if (ret)
		dev_warn(ctx->dev, "failed to %s reverse boost: %d\n",
			 enable ? "enable" : "disable", ret);
	else
		dev_info(ctx->dev, "reverse boost %s\n",
			 enable ? "enabled" : "disabled");

out:
	xiamca_unlock_active(ctx);
	return ret;
}
EXPORT_SYMBOL_GPL(xiaomi_mca_set_rev_boost_enable);

/* Read both fuel-gauge cell temperatures (0.1 C) for the SC96281 TX driver. */
int xiaomi_mca_read_cell_temp(int *t_min, int *t_max)
{
	if (!t_min || !t_max)
		return -EINVAL;

	return xiamca_read_cell_temp(t_min, t_max);
}
EXPORT_SYMBOL_GPL(xiaomi_mca_read_cell_temp);

/* Read-only check used by the SC96281 TX driver to exit on wired charging. */
bool xiaomi_mca_is_usb_online(void)
{
	struct xiaomi_mca_chg *ctx;
	u32 online = 0, vbus = 0;
	bool ret_online = false;

	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return false;

	if (!xiamca_read_u32_locked(ctx, XMCA_PROP_USB_ONLINE, &online) &&
	    online) {
		if (xiamca_read_u32_locked(ctx, XMCA_PROP_VBUS_UV, &vbus))
			ret_online = true;
		else
			ret_online = vbus >= XMCA_VBUS_ONLINE_MIN_UV;
	}

	xiamca_unlock_active(ctx);
	return ret_online;
}
EXPORT_SYMBOL_GPL(xiaomi_mca_is_usb_online);

static void xiamca_poll_work(struct work_struct *work)
{
	struct xiaomi_mca_chg *ctx = container_of(to_delayed_work(work),
						   struct xiaomi_mca_chg,
						   poll_work);
	bool online;

	xiamca_sync(ctx);
	mutex_lock(&ctx->state_lock);
	online = ctx->st.online && ctx->st.vbus_uv >= XMCA_VBUS_ONLINE_MIN_UV;
	mutex_unlock(&ctx->state_lock);
	if (!READ_ONCE(ctx->dying))
		queue_delayed_work(system_long_wq, &ctx->poll_work,
				   online ? XMCA_POLL_INTERVAL_ONLINE
					  : XMCA_POLL_INTERVAL);
}

static void xiamca_event_work(struct work_struct *work)
{
	struct xiaomi_mca_chg *ctx = container_of(work, struct xiaomi_mca_chg,
						   event_work);

	xiamca_sync(ctx);
}

/* Called with pg->client_lock spinlock held: never sleep here. */
static void xiamca_glink_pdr(void *priv, int state)
{
	struct xiaomi_mca_chg *ctx = priv;
	bool up = state == SERVREG_SERVICE_STATE_UP;

	WRITE_ONCE(ctx->service_up, up);
	if (up && !READ_ONCE(ctx->dying))
		queue_work(system_long_wq, &ctx->event_work);
}

static int xiamca_psy_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct xiaomi_mca_chg *ctx = power_supply_get_drvdata(psy);
	struct xiaomi_mca_status st;

	mutex_lock(&ctx->state_lock);
	st = ctx->st;
	mutex_unlock(&ctx->state_lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = st.online && st.vbus_uv >= XMCA_VBUS_ONLINE_MIN_UV;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = st.vbus_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW: {
		u32 ibus;
		int ret;

		if (!st.online) {
			val->intval = 0;
			return 0;
		}
		if (!mutex_trylock(&ctx->io_lock))
			return -ENODATA;
		if (READ_ONCE(ctx->service_up) && !READ_ONCE(ctx->dying) &&
		    !ctx->buck_held)
			ret = xiamca_read_u32_locked(ctx, XMCA_PROP_IBUS_UA, &ibus);
		else
			ret = -ENODATA;
		mutex_unlock(&ctx->io_lock);
		if (ret || ibus > INT_MAX)
			return -ENODATA;
		val->intval = ibus;
		break;
	}
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* Power supply CURRENT_MAX is in uA, MCA ICL is in mA. */
		val->intval = st.icl_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		if (!st.online || st.vbus_uv < XMCA_VBUS_ONLINE_MIN_UV)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (st.chg_status == 5)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (st.chg_status == 0)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static enum power_supply_property xiamca_psy_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_STATUS,
};

static const struct power_supply_desc xiamca_psy_desc = {
	.name = "xiaomi-mca-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = xiamca_psy_props,
	.num_properties = ARRAY_SIZE(xiamca_psy_props),
	.get_property = xiamca_psy_get_property,
	.no_thermal = true,
};

static int xiamca_psy_notifier_cb(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct xiaomi_mca_chg *ctx = container_of(nb, struct xiaomi_mca_chg,
						    psy_nb);
	struct power_supply *psy = data;

	if (action == PSY_EVENT_PROP_CHANGED && psy && psy != ctx->psy &&
	    !READ_ONCE(ctx->dying))
		queue_work(system_long_wq, &ctx->event_work);

	return NOTIFY_OK;
}

static void xiamca_stop(struct xiaomi_mca_chg *ctx, bool remove)
{
	mutex_lock(&xiamca_global_lock);
	if (xiamca_active == ctx)
		xiamca_active = NULL;
	mutex_unlock(&xiamca_global_lock);

	if (remove)
		power_supply_unreg_notifier(&ctx->psy_nb);

	cancel_delayed_work_sync(&ctx->poll_work);
	cancel_work_sync(&ctx->event_work);

	/*
	 * Keep dying clear until the disable transaction completes: the GLINK
	 * callback drops replies while dying is set, which turns the write
	 * into a 2 s timeout (-110).  Set dying only after the write is done.
	 */
	if (!readonly_probe && READ_ONCE(ctx->service_up)) {
		mutex_lock(&ctx->io_lock);
		xiamca_disable_main_chg_locked(ctx);
		mutex_unlock(&ctx->io_lock);
	}

	WRITE_ONCE(ctx->dying, true);

	/* Drain work that raced in while dying was still clear. */
	cancel_delayed_work_sync(&ctx->poll_work);
	cancel_work_sync(&ctx->event_work);
}

static int xiamca_probe(struct auxiliary_device *auxdev,
			const struct auxiliary_device_id *id)
{
	struct device *dev = &auxdev->dev;
	struct power_supply_config psy_cfg = {};
	struct xiaomi_mca_chg *ctx;
	int ret;

	if (!of_machine_is_compatible("xiaomi,bixi"))
		return -ENODEV;

	max_icl_ma = clamp(max_icl_ma, 500u, 2000u);
	max_ichg_ma = clamp(max_ichg_ma, 500u, 2500u);

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	mutex_init(&ctx->io_lock);
	mutex_init(&ctx->state_lock);
	spin_lock_init(&ctx->rx_lock);
	init_completion(&ctx->done);
	INIT_DELAYED_WORK(&ctx->poll_work, xiamca_poll_work);
	INIT_WORK(&ctx->event_work, xiamca_event_work);
	auxiliary_set_drvdata(auxdev, ctx);

	static char *xiamca_supplied_to[] = {
		"bq27z561-0",
		"bq27z561-1",
	};

	psy_cfg.drv_data = ctx;
	psy_cfg.supplied_to = xiamca_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(xiamca_supplied_to);
	ctx->psy = devm_power_supply_register(dev, &xiamca_psy_desc, &psy_cfg);
	if (IS_ERR(ctx->psy))
		return dev_err_probe(dev, PTR_ERR(ctx->psy),
				     "failed to register USB power supply\n");

	ctx->psy_nb.notifier_call = xiamca_psy_notifier_cb;
	ret = power_supply_reg_notifier(&ctx->psy_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register psy notifier\n");

	ctx->client = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						   xiamca_glink_cb,
						   xiamca_glink_pdr, ctx);
	if (IS_ERR(ctx->client)) {
		ret = PTR_ERR(ctx->client);
		power_supply_unreg_notifier(&ctx->psy_nb);
		return ret;
	}

	pmic_glink_client_register(ctx->client);
	queue_work(system_long_wq, &ctx->event_work);
	queue_delayed_work(system_long_wq, &ctx->poll_work,
			   msecs_to_jiffies(1000));

	dev_info(dev,
		 "xiaomi MCA charger probed (readonly=%d max_icl=%u mA max_ichg=%u mA enable_9v_pd=%d)\n",
		 readonly_probe, max_icl_ma, max_ichg_ma, enable_9v_pd);

	mutex_lock(&xiamca_global_lock);
	xiamca_active = ctx;
	mutex_unlock(&xiamca_global_lock);
	return 0;
}

static void xiamca_remove(struct auxiliary_device *auxdev)
{
	struct xiaomi_mca_chg *ctx = auxiliary_get_drvdata(auxdev);

	xiamca_stop(ctx, true);
}

static void xiamca_shutdown(struct auxiliary_device *auxdev)
{
	struct xiaomi_mca_chg *ctx = auxiliary_get_drvdata(auxdev);

	xiamca_stop(ctx, false);
}

static const struct auxiliary_device_id xiamca_id_table[] = {
	{ .name = "pmic_glink.power-supply", },
	{ },
};
MODULE_DEVICE_TABLE(auxiliary, xiamca_id_table);

static struct auxiliary_driver xiamca_driver = {
	.name = "xiaomi_mca_chg",
	.probe = xiamca_probe,
	.remove = xiamca_remove,
	.shutdown = xiamca_shutdown,
	.id_table = xiamca_id_table,
};
module_auxiliary_driver(xiamca_driver);

MODULE_DESCRIPTION("Xiaomi bixi ADSP MCA main-buck charger driver");
MODULE_LICENSE("GPL");
