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
#include <crypto/sha2.h>
#include <linux/auxiliary_bus.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/random.h>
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

/* Fixed low 0x210xx UVDM properties (unshifted across HyperOS 2/3/4 ADSP) */
#define XMCA_PD_PROP_VERIFY_PROCESS	0x21002
#define XMCA_PD_PROP_VDM_BASE		0x21003
#define XMCA_PD_PROP_VDM_VERSION	0x21003 /* cmd 1 */
#define XMCA_PD_PROP_VDM_VOLTAGE	0x21004 /* cmd 2 */
#define XMCA_PD_PROP_VDM_TEMP		0x21005 /* cmd 3 */
#define XMCA_PD_PROP_VDM_SESSION_SEED	0x21006 /* cmd 4 */
#define XMCA_PD_PROP_VDM_AUTH		0x21007 /* cmd 5 */
#define XMCA_PD_PROP_VDM_VERIFIED	0x21008 /* cmd 6 */
#define XMCA_PD_PROP_VDM_REMOVE_COMP	0x21009 /* cmd 7 */
#define XMCA_PD_PROP_VDM_REV_AUTH	0x2100a /* cmd 8 */
#define XMCA_PD_PROP_VDM_REQ_PD_DR	0x2100c /* request UFP=1 / DFP=2 */

/* Mid 0x210xx properties (shifted by -1 on legacy ADSP before USB_VID/VDO) */
#define XMCA_PD_PROP_DATA_ROLE		0x2100d
#define XMCA_PD_PROP_CURRENT_STATE	0x2100e
#define XMCA_PD_PROP_ADAPTER_ID	0x2100f
#define XMCA_PD_PROP_USB_VID		0x21010
#define XMCA_PD_PROP_PRODUCT_VDO	0x21011

/* High 0x210xx properties (shifted by -3 on legacy ADSP) */
#define XMCA_PD_PROP_ADAPTER_SVID	0x21012
#define XMCA_PD_PROP_PD_VERIFIED	0x21013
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

#define XMCA_MI_ADAPTER_SVID		0x2717
#define XMCA_PD_DR_UFP			1
#define XMCA_PD_DR_DFP			2

/* Older modem_a ADSP firmware shifts the high 0x210xx PD prop table down by 3. */
#define XMCA_PD_PROP_DELTA_LEGACY	3

#define XMCA_PD_MAX_PDOS		7
#define XMCA_PD_PDO_WORDS		3
#define XMCA_PD_PDO_BYTES	(XMCA_PD_MAX_PDOS * XMCA_PD_PDO_WORDS * sizeof(__le32))
#define XMCA_PD_PPS_STEP_MV		20
#define XMCA_PD_PPS_STEP_MA		50
#define XMCA_PD_PPS_BUCK_MAX_MA	2400
#define XMCA_PD_PPS_CP_MAX_MA		6500
#define XMCA_PD_5V_MV			5000
#define XMCA_FINISH_SOC			95 /* Hand off 9V buck -> 5V trickle at 95% weighted SOC */

#define XMCA_VBUS_ONLINE_MIN_UV	4200000
#define XMCA_9V_VBUS_MIN_UV		8400000
#define XMCA_9V_VBUS_MAX_UV		9600000
#define XMCA_9V_TARGET_MV		9000
#define XMCA_9V_ICL_MAX_MA		2200
#define XMCA_9V_ICHG_MAX_MA		3600
#define XMCA_5V_ICL_MAX_MA		2000
#define XMCA_5V_ICHG_MAX_MA		2200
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
	bool mi_auth_tried;
	bool mi_pd_verified;
	int pd_prop_delta;		/* ADSP high 0x210xx table shift: 0 or -3 */
	u32 adapter_svid;
	u32 adapter_id;
	enum xiamca_pd_9v_kind pd_9v_kind;
	u32 pd_9v_ma;
	u32 pps_min_mv;
	u32 pps_max_mv;
	u32 pps_max_ma;
	bool buck_held;
	bool finish_5v;
	bool finish_5v_sent;
	u32 jeita_ichg_ma;
	bool logged_once;
	struct xiaomi_mca_status st;
	struct xiaomi_mca_status last_st;

	struct delayed_work poll_work;
	struct work_struct event_work;
	struct notifier_block psy_nb;
	struct power_supply *psy;
};

/* Map a HyperOS 4 high PD prop ID (>= 0x21012) to the active ADSP table. */
static inline u32 xiamca_pd_prop(const struct xiaomi_mca_chg *ctx, u32 base)
{
	return (u32)((int)base + ctx->pd_prop_delta);
}

/* Map a mid PD prop ID (0x2100d..0x2100f) before USB_VID/PRODUCT_VDO. */
static inline u32 xiamca_pd_mid_prop(const struct xiaomi_mca_chg *ctx, u32 base)
{
	return ctx->pd_prop_delta < 0 ? base - 1 : base;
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

static unsigned int max_icl_ma = 2000;
module_param(max_icl_ma, uint, 0444);
MODULE_PARM_DESC(max_icl_ma, "5V input current limit in mA (clamped to 500..2200)");

static unsigned int max_ichg_ma = 2200;
module_param(max_ichg_ma, uint, 0444);
MODULE_PARM_DESC(max_ichg_ma, "5V charge current limit in mA (clamped to 500..2800)");

static bool enable_9v_pd = true;
module_param(enable_9v_pd, bool, 0444);
MODULE_PARM_DESC(enable_9v_pd, "Allow safe 9V PD/PPS negotiation (default: true)");

static bool enable_mi_auth = true;
module_param(enable_mi_auth, bool, 0644);
MODULE_PARM_DESC(enable_mi_auth,
		 "Authenticate Xiaomi 0x2717 PD adapters to unlock 67W MiPPS APDO (default: true)");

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
 * Public Xiaomi MiPPS (0x2717) UVDM challenge-response protocol tables
 * (10 session seeds x 16B and 10 corresponding HMAC-SHA256 keys x 32B).
 */
static const u8 xiamca_mi_session_seeds[10][16] = {
	{ 0xd6, 0xe9, 0x77, 0x05, 0x06, 0xc7, 0xf5, 0xf4,
	  0xdf, 0x7a, 0x40, 0x00, 0x8c, 0x74, 0x67, 0xb8 },
	{ 0x09, 0x60, 0x4e, 0xb9, 0xad, 0x37, 0xe1, 0x7b,
	  0xd6, 0xb2, 0xa4, 0xf2, 0xa3, 0x51, 0x59, 0x84 },
	{ 0xf6, 0x29, 0x5c, 0xe3, 0xbd, 0xe8, 0x67, 0x8c,
	  0x9f, 0xfe, 0xab, 0x61, 0x60, 0x98, 0xab, 0xa0 },
	{ 0xae, 0x0c, 0x8e, 0xe9, 0xb0, 0x5b, 0xa2, 0x33,
	  0x79, 0x9b, 0xad, 0xcb, 0x9f, 0xa2, 0x2b, 0x41 },
	{ 0x56, 0xb7, 0x47, 0x0c, 0x9d, 0x6f, 0x22, 0xca,
	  0x00, 0x3e, 0x40, 0x32, 0x6f, 0xa7, 0x7e, 0xb5 },
	{ 0x60, 0x19, 0xb4, 0x57, 0xcd, 0x77, 0xfd, 0x5f,
	  0xed, 0xff, 0xdc, 0x3d, 0x0e, 0xd0, 0x61, 0x06 },
	{ 0x09, 0xe4, 0x7c, 0x32, 0x76, 0x0f, 0xb2, 0xfa,
	  0xcf, 0xc5, 0x84, 0x3d, 0xf0, 0x71, 0x64, 0x65 },
	{ 0xa6, 0x01, 0x93, 0x4c, 0x14, 0x03, 0xbf, 0xd9,
	  0x55, 0xeb, 0xd7, 0x7f, 0x50, 0x9b, 0xa1, 0x7f },
	{ 0x3e, 0x02, 0xb4, 0x4e, 0x19, 0xdc, 0x24, 0xf4,
	  0x38, 0xe6, 0x2f, 0x02, 0x6a, 0xde, 0x4a, 0xa7 },
	{ 0x34, 0x3d, 0x6b, 0x41, 0xb9, 0x00, 0xbe, 0xb4,
	  0xc8, 0xbf, 0x0e, 0x8f, 0xa7, 0xdf, 0x8c, 0x13 },
};

static const u8 xiamca_mi_adapter_keys[10][32] = {
	{ 0x5c, 0x4d, 0x41, 0x79, 0xda, 0x15, 0x01, 0xed,
	  0x11, 0x74, 0x74, 0x92, 0xe2, 0x60, 0x83, 0xd9,
	  0x6b, 0x8f, 0xbc, 0x73, 0xc8, 0x2e, 0x7b, 0xdf,
	  0x5d, 0x32, 0x55, 0xc2, 0xa0, 0x36, 0xa1, 0xdc },
	{ 0x45, 0x54, 0xea, 0x90, 0x7f, 0xc3, 0x25, 0x0d,
	  0x20, 0x78, 0xbd, 0x62, 0x77, 0xd6, 0xcf, 0x0c,
	  0xb8, 0x23, 0xe6, 0x22, 0x58, 0xd0, 0x87, 0x37,
	  0x8a, 0xf2, 0x9c, 0x46, 0x6b, 0x10, 0x10, 0x26 },
	{ 0x83, 0xd3, 0x06, 0x25, 0xcb, 0x0f, 0x7c, 0xe6,
	  0xd4, 0x96, 0x49, 0xff, 0x4c, 0xfc, 0xf9, 0xce,
	  0xbe, 0x62, 0x46, 0x9b, 0x57, 0xe3, 0x1b, 0xa6,
	  0x2d, 0x01, 0xde, 0x28, 0x10, 0xff, 0x62, 0x1a },
	{ 0xa1, 0x44, 0x73, 0x05, 0x16, 0x6b, 0x4a, 0x78,
	  0x6d, 0xf5, 0xdd, 0xd7, 0x07, 0xa8, 0x36, 0x0a,
	  0x73, 0x28, 0xce, 0xd7, 0x03, 0x84, 0x87, 0x60,
	  0x7f, 0xa2, 0x11, 0x28, 0xa1, 0x5d, 0x18, 0x64 },
	{ 0xe4, 0xfb, 0x00, 0xaf, 0xd1, 0x51, 0x86, 0xaf,
	  0x1a, 0x44, 0x50, 0x20, 0x05, 0xd3, 0xd1, 0xb0,
	  0xb1, 0xe9, 0xd1, 0xa6, 0x36, 0xa5, 0x1c, 0x26,
	  0x34, 0x94, 0x22, 0xe7, 0xdb, 0xad, 0xc2, 0x73 },
	{ 0x46, 0xb8, 0xca, 0xe9, 0xa4, 0x6a, 0x32, 0x54,
	  0xee, 0x55, 0x12, 0x82, 0xcf, 0x07, 0xb7, 0xbb,
	  0x6b, 0x2e, 0xf1, 0x2b, 0xf6, 0x15, 0x46, 0x3c,
	  0x23, 0x9b, 0xb6, 0x3b, 0x98, 0x4e, 0x42, 0xa9 },
	{ 0xea, 0xf4, 0x5b, 0x6f, 0xf3, 0xcc, 0xce, 0x76,
	  0x9e, 0x82, 0xbd, 0x0b, 0x00, 0x7b, 0x69, 0xc4,
	  0x06, 0xa6, 0x6b, 0x98, 0xf4, 0x27, 0xa2, 0xbb,
	  0xe4, 0x55, 0xd1, 0xff, 0xcb, 0x1e, 0xcd, 0xcc },
	{ 0xe7, 0x87, 0xdb, 0x56, 0x8b, 0x7d, 0x70, 0x4d,
	  0x29, 0xcc, 0x50, 0xa2, 0xbb, 0x1e, 0x97, 0x1f,
	  0x6f, 0x1f, 0xd7, 0xfe, 0x96, 0x04, 0xde, 0xb4,
	  0xd4, 0xa1, 0xa7, 0xa7, 0x2c, 0x63, 0xff, 0x42 },
	{ 0xb5, 0xf7, 0x04, 0xa7, 0x5d, 0x0d, 0xb5, 0x4a,
	  0x0b, 0x5e, 0x73, 0x17, 0x79, 0x94, 0x9b, 0x32,
	  0x11, 0x05, 0xad, 0xc9, 0xd5, 0xc0, 0x85, 0x8c,
	  0x50, 0xef, 0xc9, 0xbf, 0x92, 0x89, 0x2c, 0xf4 },
	{ 0xdf, 0x47, 0xcc, 0x32, 0x49, 0x83, 0x3b, 0xde,
	  0xfe, 0xb4, 0xa0, 0x4a, 0x25, 0x74, 0x89, 0xfc,
	  0x75, 0x00, 0xd8, 0x27, 0xb2, 0xb6, 0x6b, 0x26,
	  0x89, 0xbd, 0xed, 0x7f, 0xfe, 0x49, 0x46, 0x5e },
};

/* Swap each 32-bit word between wire big-endian octets and ADSP u32 layout. */
static void xiamca_vdm_swap_words16(u8 out[16], const u8 in[16])
{
	unsigned int i;

	for (i = 0; i < 16; i += 4) {
		out[i + 0] = in[i + 3];
		out[i + 1] = in[i + 2];
		out[i + 2] = in[i + 1];
		out[i + 3] = in[i + 0];
	}
}

static bool xiamca_ct_eq16(const u8 a[16], const u8 b[16])
{
	u8 diff = 0;
	unsigned int i;

	for (i = 0; i < 16; i++)
		diff |= a[i] ^ b[i];

	return diff == 0;
}

/*
 * Read the 0x21014 PDO list (7 x 3 x __le32 = 84 bytes), the adapter SVID
 * (0x21012) and the PPS capabilities (0x21017/0x21016); prefer a 9V-capable
 * PPS APDO, falling back to a 9V Fixed PDO when no PPS option exists.  Only
 * PDOs with max_mv > 0 && max_ma > 0 are logged.
 *
 * Older modem_a ADSP firmware shifts the high 0x210xx PD table down by 3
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

	ret = xiamca_read_raw(ctx, xiamca_pd_prop(ctx, XMCA_PD_PROP_PDOS),
			      raw, sizeof(raw));
	if ((ret || !xiamca_pdo_is_valid(raw)) && ctx->pd_prop_delta == 0) {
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
		ctx->adapter_svid = svid;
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

	if (pps_max_cur >= 2000 && pps_max_cur <= 7000 &&
	    pps_max_volt >= 9000 && pps_max_volt <= 22000) {
		if (ctx->pps_max_mv == 0)
			ctx->pps_min_mv = 5000;
		if (pps_max_volt > ctx->pps_max_mv)
			ctx->pps_max_mv = pps_max_volt;
		if (pps_max_cur > ctx->pps_max_ma)
			ctx->pps_max_ma = pps_max_cur;
	}

	pe_state = xiamca_read_u32_or_ffff_locked(ctx,
						  xiamca_pd_mid_prop(ctx,
								     XMCA_PD_PROP_CURRENT_STATE));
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
						    xiamca_pd_mid_prop(ctx,
								       XMCA_PD_PROP_ADAPTER_ID));
	if (adapter_id != U32_MAX && adapter_id != 0)
		ctx->adapter_id = adapter_id;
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
		ctx->pd_9v_ma = (pps_max_cur >= 1000 && pps_max_cur <= 7000) ?
				pps_max_cur : 2000;
	}
}

static int xiamca_wait_uvdm_state_locked(struct xiaomi_mca_chg *ctx,
					 u32 want_cmd, unsigned int init_ms,
					 unsigned int timeout_ms)
{
	unsigned int elapsed = 0;
	u32 st = 0;
	int ret;

	if (init_ms)
		msleep(init_ms);

	while (elapsed <= timeout_ms) {
		ret = xiamca_read_u32_locked(ctx,
					     xiamca_pd_prop(ctx, XMCA_PD_PROP_UVDM_STATE),
					     &st);
		if (!ret && st == want_cmd)
			return 0;
		msleep(25);
		elapsed += 25;
	}

	dev_warn(ctx->dev, "MiPPS UVDM cmd %u timed out (last uvdm_state=%u)\n",
		 want_cmd, st);
	return -ETIMEDOUT;
}

static bool xiamca_verify_adapter_hmac(u32 seed_idx, const u8 challenge[16],
				       u32 adapter_id, const u8 rx_digest[16],
				       u8 out_full_digest[SHA256_DIGEST_SIZE])
{
	u8 msg[20];

	if (!adapter_id || adapter_id == U32_MAX)
		return false;

	memcpy(msg, challenge, 16);
	msg[16] = (u8)(adapter_id >> 24);
	msg[17] = (u8)(adapter_id >> 16);
	msg[18] = (u8)(adapter_id >> 8);
	msg[19] = (u8)adapter_id;

	hmac_sha256_usingrawkey(xiamca_mi_adapter_keys[seed_idx], 32,
				msg, sizeof(msg), out_full_digest);
	memzero_explicit(msg, sizeof(msg));

	return xiamca_ct_eq16(rx_digest, out_full_digest);
}

/*
 * Perform the Xiaomi 0x2717 UVDM mutual HMAC-SHA256 handshake over ADSP GLINK
 * to unlock the full 67W (11V / 6.1A..6.7A) Mi Turbo Charge PPS APDO.
 * Caller must hold ctx->io_lock while the main buck is at 5V (before CP start).
 */
static void xiamca_try_mi_pd_auth_locked(struct xiaomi_mca_chg *ctx,
					 u32 real_type)
{
	u8 wire_buf[16] = {}, challenge[16] = {}, rx_digest[16] = {};
	u8 full_digest[SHA256_DIGEST_SIZE] = {};
	u32 seed_idx, role = 0, cand_id = 0;
	unsigned int cmd, attempt;
	bool matched = false;
	int ret;

	ctx->mi_auth_tried = true;
	if (readonly_probe || !enable_mi_auth)
		return;

	dev_info(ctx->dev,
		 "MiPPS: starting Xiaomi 0x2717 UVDM authentication (pre-auth PPS %u mV / %u mA)\n",
		 ctx->pps_max_mv, ctx->pps_max_ma);

	ret = xiamca_write_u32_locked(ctx, XMCA_PD_PROP_VERIFY_PROCESS, 1);
	if (ret) {
		dev_warn(ctx->dev, "MiPPS: failed to set VERIFY_PROCESS=1: %d\n",
			 ret);
		return;
	}

	/* Ensure DFP data role so the port can initiate UVDM commands. */
	if (xiamca_read_u32_locked(ctx,
				   xiamca_pd_mid_prop(ctx, XMCA_PD_PROP_DATA_ROLE),
				   &role) || role != XMCA_PD_DR_DFP) {
		xiamca_write_u32_locked(ctx, XMCA_PD_PROP_VDM_REQ_PD_DR,
					XMCA_PD_DR_DFP);
		for (attempt = 0; attempt < 15; attempt++) {
			msleep(40);
			if (!xiamca_read_u32_locked(ctx,
						    xiamca_pd_mid_prop(ctx,
								       XMCA_PD_PROP_DATA_ROLE),
						    &role) &&
			    role == XMCA_PD_DR_DFP)
				break;
		}
		dev_info(ctx->dev, "MiPPS: data_role=%u after DR_Swap request\n",
			 role);
	}

	/* Commands 1..3: version, voltage, temperature queries. */
	for (cmd = 1; cmd <= 3; cmd++) {
		ret = xiamca_write_u32_locked(ctx,
					      XMCA_PD_PROP_VDM_BASE + (cmd - 1),
					      0);
		if (ret) {
			dev_warn(ctx->dev,
				 "MiPPS: VDM cmd %u write failed: %d\n",
				 cmd, ret);
			goto out_end_verify;
		}
		ret = xiamca_wait_uvdm_state_locked(ctx, cmd, 15, 500);
		if (ret)
			goto out_end_verify;
	}

	/* Command 4: send 16-byte session seed. */
	seed_idx = get_random_u32_below(ARRAY_SIZE(xiamca_mi_session_seeds));
	xiamca_vdm_swap_words16(wire_buf, xiamca_mi_session_seeds[seed_idx]);
	ret = xiamca_xfer_locked(ctx, XMCA_PD_PROP_VDM_SESSION_SEED,
				 XMCA_OPCODE_WRITE, wire_buf, NULL,
				 sizeof(wire_buf));
	if (ret) {
		dev_warn(ctx->dev, "MiPPS: SESSION_SEED write failed: %d\n",
			 ret);
		goto out_end_verify;
	}
	ret = xiamca_wait_uvdm_state_locked(ctx, 4, 120, 1000);
	if (ret)
		goto out_end_verify;

	/* Command 5: send 16-byte random challenge and read adapter HMAC. */
	get_random_bytes(challenge, sizeof(challenge));
	xiamca_vdm_swap_words16(wire_buf, challenge);
	ret = xiamca_xfer_locked(ctx, XMCA_PD_PROP_VDM_AUTH,
				 XMCA_OPCODE_WRITE, wire_buf, NULL,
				 sizeof(wire_buf));
	if (ret) {
		dev_warn(ctx->dev, "MiPPS: AUTH challenge write failed: %d\n",
			 ret);
		goto out_end_verify;
	}
	ret = xiamca_wait_uvdm_state_locked(ctx, 5, 150, 1200);
	if (ret)
		goto out_end_verify;

	memset(wire_buf, 0, sizeof(wire_buf));
	ret = xiamca_read_raw(ctx, XMCA_PD_PROP_VDM_AUTH, wire_buf,
			      sizeof(wire_buf));
	if (ret) {
		dev_warn(ctx->dev, "MiPPS: AUTH digest read failed: %d\n", ret);
		goto out_end_verify;
	}
	xiamca_vdm_swap_words16(rx_digest, wire_buf);

	/* Read ADAPTER_ID (check mid-table prop and fallback candidates). */
	if (!xiamca_read_u32_locked(ctx,
				    xiamca_pd_mid_prop(ctx, XMCA_PD_PROP_ADAPTER_ID),
				    &cand_id) && cand_id)
		ctx->adapter_id = cand_id;

	matched = xiamca_verify_adapter_hmac(seed_idx, challenge,
					     ctx->adapter_id, rx_digest,
					     full_digest);
	if (!matched) {
		static const u32 alt_props[] = { 0x2100e, 0x2100f, 0x2100c };
		unsigned int k;

		for (k = 0; k < ARRAY_SIZE(alt_props); k++) {
			u32 aid = 0;

			if (!xiamca_read_u32_locked(ctx, alt_props[k], &aid) &&
			    aid && aid != ctx->adapter_id &&
			    xiamca_verify_adapter_hmac(seed_idx, challenge, aid,
						       rx_digest, full_digest)) {
				ctx->adapter_id = aid;
				matched = true;
				break;
			}
		}
	}

	if (!matched) {
		dev_warn(ctx->dev,
			 "MiPPS: HMAC mismatch (seed=%u adapter_id=0x%08x); falling back to standard PPS\n",
			 seed_idx, ctx->adapter_id);
		xiamca_write_u32_locked(ctx, XMCA_PD_PROP_VDM_VERIFIED, 0);
		goto out_end_verify;
	}

	/* Command 6: notify adapter verification succeeded. */
	xiamca_write_u32_locked(ctx, XMCA_PD_PROP_VDM_VERIFIED, 1);
	msleep(60);

	/* Command 8: send reverse authentication digest[16..31] (best-effort). */
	xiamca_vdm_swap_words16(wire_buf, full_digest + 16);
	if (!xiamca_xfer_locked(ctx, XMCA_PD_PROP_VDM_REV_AUTH,
				XMCA_OPCODE_WRITE, wire_buf, NULL,
				sizeof(wire_buf)))
		xiamca_wait_uvdm_state_locked(ctx, 8, 40, 500);

	/* Command 7 & ADSP PD_VERIFIED=1: unlock 67W MiPPS APDO capability. */
	xiamca_write_u32_locked(ctx, XMCA_PD_PROP_VDM_REMOVE_COMP, 1);
	msleep(40);
	xiamca_write_u32_locked(ctx,
				xiamca_pd_prop(ctx, XMCA_PD_PROP_PD_VERIFIED),
				1);
	ctx->mi_pd_verified = true;

out_end_verify:
	xiamca_write_u32_locked(ctx, XMCA_PD_PROP_VERIFY_PROCESS, 0);
	memzero_explicit(challenge, sizeof(challenge));
	memzero_explicit(full_digest, sizeof(full_digest));
	memzero_explicit(wire_buf, sizeof(wire_buf));

	if (!ctx->mi_pd_verified)
		return;

	/*
	 * Wait up to ~900 ms for the Xiaomi adapter to re-advertise its
	 * unlocked 67W Source_Capabilities (5..11V @ 6.1A..6.7A) and refresh
	 * the cached PDO table.
	 */
	for (attempt = 0; attempt < 6; attempt++) {
		msleep(150);
		xiamca_read_pdos_locked(ctx, real_type);
		if (ctx->pps_max_ma >= 5500)
			break;
	}
	dev_info(ctx->dev,
		 "MiPPS: Xiaomi Turbo Charge verified (adapter_id=0x%08x): PPS %u..%u mV @ %u mA\n",
		 ctx->adapter_id, ctx->pps_min_mv, ctx->pps_max_mv,
		 ctx->pps_max_ma);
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

	if (!cur.online) {
		ctx->finish_5v = false;
		ctx->finish_5v_sent = false;
	}
	if (!online_ok) {
		ctx->pd_9v_tried = false;
		ctx->pd_pdos_done = false;
		ctx->mi_auth_tried = false;
		ctx->mi_pd_verified = false;
		ctx->adapter_svid = 0;
		ctx->adapter_id = 0;
		ctx->pd_9v_kind = XMCA_PD_9V_NONE;
		ctx->pd_9v_ma = 0;
		ctx->pd_prop_delta = 0;
		ctx->pps_min_mv = 0;
		ctx->pps_max_mv = 0;
		ctx->pps_max_ma = 0;
		ctx->buck_held = false;
	}

	if (cur.online && xiamca_is_pd_type(cur.real_type)) {
		if (!ctx->pd_pdos_done) {
			ctx->pd_pdos_done = true;
			xiamca_read_pdos_locked(ctx, cur.real_type);
		} else if (!ctx->buck_held && !ctx->mi_auth_tried &&
			   ctx->adapter_svid == 0) {
			u32 svid = 0;

			if (!xiamca_read_u32_locked(ctx,
						    xiamca_pd_prop(ctx,
								   XMCA_PD_PROP_ADAPTER_SVID),
						    &svid) && svid) {
				ctx->adapter_svid = svid;
				dev_info(ctx->dev,
					 "PD late SVID discovered: 0x%04x\n",
					 svid);
			}
		}

		if (!ctx->buck_held && !ctx->mi_auth_tried &&
		    ctx->adapter_svid == XMCA_MI_ADAPTER_SVID &&
		    ctx->pps_max_ma < 6000)
			xiamca_try_mi_pd_auth_locked(ctx, cur.real_type);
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

	/* Check weighted dual-cell SOC while on main buck so 9V buck drops to
	 * 5V trickle cleanly once weighted SOC reaches 95%.
	 */
	if (!ctx->finish_5v) {
		static const char * const fg_names[] = {
			"bq27z561-0",
			"bq27z561-1",
		};
		static const u32 def_mah[] = { 3900, 1265 };
		u64 weighted_sum = 0, weight_tot = 0;
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(fg_names); i++) {
			struct power_supply *psy = power_supply_get_by_name(fg_names[i]);
			union power_supply_propval cval = {}, dval = {};
			u32 w = def_mah[i];

			if (!psy)
				continue;
			if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY,
						       &cval) &&
			    cval.intval >= 0 && cval.intval <= 100) {
				if (!power_supply_get_property(psy,
							       POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
							       &dval) &&
				    dval.intval >= 500000)
					w = (u32)(dval.intval / 1000);
				weighted_sum += (u64)cval.intval * w;
				weight_tot += w;
			}
			power_supply_put(psy);
		}
		if (weight_tot > 0 &&
		    (int)div64_u64(weighted_sum + weight_tot / 2, weight_tot) >=
		    XMCA_FINISH_SOC) {
			ctx->finish_5v = true;
			dev_info(ctx->dev,
				 "weighted SOC >= %d%% on main buck: switching to 5V trickle\n",
				 XMCA_FINISH_SOC);
		}
	}

	if (ctx->finish_5v && !ctx->finish_5v_sent &&
	    xiamca_is_pd_type(cur.real_type) &&
	    xiamca_vbus_is_9v(cur.vbus_uv)) {
		ctx->finish_5v_sent = true;
		xiamca_write_u32_locked(ctx,
					xiamca_pd_prop(ctx, XMCA_PD_PROP_FIXED_VOLT),
					XMCA_PD_5V_MV);
	}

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
					   XMCA_PD_PPS_BUCK_MAX_MA);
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
		u32 pps_ma = min_t(u32, ctx->pd_9v_ma, XMCA_PD_PPS_BUCK_MAX_MA);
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
 * state machine.  Returns -EAGAIN until a PPS APDO is available, Xiaomi 0x2717
 * UVDM authentication (if applicable) has finished, and VBUS is online.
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

	/* If a Xiaomi 0x2717 adapter was just detected, let xiamca_sync()
	 * complete UVDM 67W authentication before the charge pump locks buck.
	 */
	if (enable_mi_auth && !ctx->buck_held && !ctx->mi_auth_tried &&
	    ctx->adapter_svid == XMCA_MI_ADAPTER_SVID &&
	    ctx->pps_max_ma < 6000) {
		queue_work(system_long_wq, &ctx->event_work);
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
 * Request a PPS voltage/current pair; clamped to the adapter's advertised
 * APDO ceiling (up to 6500 mA for authenticated 67W Xiaomi MiPPS adapters).
 */
int xiamca_pps_select(u32 mv, u32 ma)
{
	struct xiaomi_mca_chg *ctx;
	u32 cap_ma, sel;
	int ret;

	ctx = xiamca_lock_active();
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	cap_ma = ctx->pps_max_ma >= 1000u ?
		 min_t(u32, ctx->pps_max_ma, XMCA_PD_PPS_CP_MAX_MA) : 5000u;
	mv = clamp(mv, 5000u, 11000u);
	ma = clamp(ma, 1000u, cap_ma);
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
 * Read both fuel-gauge cell voltages (mV) and the capacity-weighted pack
 * state of charge (%) for the Rust sc8541 state machine.  Using capacity
 * weighting (base ~3900 mAh + flip ~1265 mAh) prevents the smaller flip cell
 * from prematurely tripping the SOC cutoff around ~80% pack SOC while still
 * enforcing strict per-cell vbat_max_mv voltage limits.
 */
int xiamca_read_cells(u32 *vbat_min_mv, u32 *vbat_max_mv, int *soc_max)
{
	static const char * const names[] = {
		"bq27z561-0",
		"bq27z561-1",
	};
	static const u32 def_mah[] = { 3900, 1265 };
	struct xiaomi_mca_chg *ctx;
	u32 vmin = U32_MAX, vmax = 0;
	u64 weighted_soc_sum = 0, weight_total = 0;
	int soc_max_raw = 0, soc_report = 0;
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
		union power_supply_propval vval = {}, cval = {}, dval = {};
		u32 mv, weight = def_mah[i];

		psy = power_supply_get_by_name(names[i]);
		if (!psy)
			continue;

		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
						&vval);
		if (!ret)
			ret = power_supply_get_property(psy,
							POWER_SUPPLY_PROP_CAPACITY,
							&cval);
		if (!ret &&
		    !power_supply_get_property(psy,
					       POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
					       &dval) &&
		    dval.intval >= 500000)
			weight = (u32)(dval.intval / 1000);
		power_supply_put(psy);
		if (ret || vval.intval <= 0)
			continue;

		mv = (u32)vval.intval / 1000;
		if (!got) {
			vmin = mv;
			vmax = mv;
			soc_max_raw = cval.intval;
			got = true;
		} else {
			vmin = min(vmin, mv);
			vmax = max(vmax, mv);
			soc_max_raw = max(soc_max_raw, cval.intval);
		}
		if (cval.intval >= 0 && cval.intval <= 100) {
			weighted_soc_sum += (u64)cval.intval * weight;
			weight_total += weight;
		}
	}

	if (!got) {
		ret = -ENODEV;
		goto out;
	}

	soc_report = weight_total > 0 ?
		     (int)div64_u64(weighted_soc_sum + weight_total / 2,
				    weight_total) :
		     soc_max_raw;

	*vbat_min_mv = vmin;
	*vbat_max_mv = vmax;
	*soc_max = soc_report;
	/* Only inhibit 9V main-buck handoff once weighted pack SOC >= 95%. */
	if (ctx->buck_held && soc_report >= XMCA_FINISH_SOC && !ctx->finish_5v) {
		ctx->finish_5v = true;
		dev_info(ctx->dev,
			 "weighted SOC %d%% (cell max %d%%): inhibit 9V after pump release\n",
			 soc_report, soc_max_raw);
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

	max_icl_ma = clamp(max_icl_ma, 500u, 2200u);
	max_ichg_ma = clamp(max_ichg_ma, 500u, 2800u);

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
