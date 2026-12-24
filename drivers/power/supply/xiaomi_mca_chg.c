// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi MCA (bixi) main-buck charger control over ADSP PMIC GLINK.
 *
 * Uses the Xiaomi ADSP fixed-size property protocol on PMIC_GLINK_OWNER_BATTMGR
 * (0x800a) to drive only the PMIH010x main buck charger. It never touches the
 * sc8541 charge pump, wireless/OTG paths, or hardware VTERM/ITERM/VINDPM limits.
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
#define XMCA_POLL_INTERVAL		(5 * HZ)

/* PMIH010x main-buck property IDs on owner 0x800a */
#define XMCA_PROP_CHG_STATUS		0x2001
#define XMCA_PROP_ICHG			0x2005
#define XMCA_PROP_ICL			0x2008
#define XMCA_PROP_INPUT_SUSPEND	0x2019
#define XMCA_PROP_CHG_EN		0x2003
#define XMCA_PROP_VTERM			0x2007
#define XMCA_PROP_VBUS_UV		0x20002
#define XMCA_PROP_USB_ONLINE		0x20001
#define XMCA_PROP_USB_REAL_TYPE	0x2000c
#define XMCA_PD_PROP_FIXED_VOLT	0x2101b

#define XMCA_VBUS_ONLINE_MIN_UV	4200000
#define XMCA_9V_VBUS_MIN_UV		8400000
#define XMCA_9V_VBUS_MAX_UV		9600000
#define XMCA_9V_TARGET_MV		9000
#define XMCA_9V_ICL_MA			1600
#define XMCA_9V_ICHG_MA		2000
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

struct xiaomi_mca_status {
	u32 online;
	u32 real_type;
	u32 vbus_uv;
	u32 chg_status;
	u32 icl_ma;
	u32 vterm_mv;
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
	bool logged_once;
	struct xiaomi_mca_status st;
	struct xiaomi_mca_status last_st;

	struct delayed_work poll_work;
	struct work_struct event_work;
	struct notifier_block psy_nb;
	struct power_supply *psy;
};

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

static bool enable_9v_pd;
module_param(enable_9v_pd, bool, 0444);
MODULE_PARM_DESC(enable_9v_pd, "Allow requesting 9V fixed PD PDO when USB PD is active");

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
	bool service_up;
	u32 icl_ma = max_icl_ma, ichg_ma = max_ichg_ma;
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

	mutex_lock(&ctx->state_lock);
	ctx->st = cur;
	mutex_unlock(&ctx->state_lock);
	xiamca_log_status(ctx, &cur);

	if (readonly_probe)
		goto out_unlock;

	online_ok = cur.online && cur.vbus_uv >= XMCA_VBUS_ONLINE_MIN_UV;
	if (!online_ok) {
		if (ctx->charging_enabled) {
			ctx->charging_enabled = false;
			xiamca_disable_main_chg_locked(ctx);
		}
		ctx->pd_9v_tried = false;
		goto out_unlock;
	}

	if (enable_9v_pd && xiamca_is_pd_type(cur.real_type) &&
	    xiamca_vbus_is_9v(cur.vbus_uv)) {
		icl_ma = XMCA_9V_ICL_MA;
		ichg_ma = XMCA_9V_ICHG_MA;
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

	/*
	 * Ask ADSP PD for the 9V fixed PDO once per plug session; the next poll
	 * applies 9V current limits only after VBUS is measured at 9V.
	 */
	if (enable_9v_pd && xiamca_is_pd_type(cur.real_type) &&
	    !xiamca_vbus_is_9v(cur.vbus_uv) && !ctx->pd_9v_tried) {
		ctx->pd_9v_tried = true;
		ret = xiamca_write_u32_locked(ctx, XMCA_PD_PROP_FIXED_VOLT,
					      XMCA_9V_TARGET_MV);
		if (ret)
			dev_warn(ctx->dev, "failed to request 9V PD PDO: %d\n", ret);
		else
			dev_info(ctx->dev, "requested 9V fixed PD PDO (%u mV)\n",
				 XMCA_9V_TARGET_MV);
	}

out_unlock:
	mutex_unlock(&ctx->io_lock);
}

static void xiamca_poll_work(struct work_struct *work)
{
	struct xiaomi_mca_chg *ctx = container_of(to_delayed_work(work),
						   struct xiaomi_mca_chg,
						   poll_work);

	xiamca_sync(ctx);
	if (!READ_ONCE(ctx->dying))
		queue_delayed_work(system_long_wq, &ctx->poll_work,
				   XMCA_POLL_INTERVAL);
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
	if (remove)
		power_supply_unreg_notifier(&ctx->psy_nb);

	WRITE_ONCE(ctx->dying, true);
	cancel_delayed_work_sync(&ctx->poll_work);
	cancel_work_sync(&ctx->event_work);

	if (!readonly_probe && READ_ONCE(ctx->service_up)) {
		mutex_lock(&ctx->io_lock);
		xiamca_disable_main_chg_locked(ctx);
		mutex_unlock(&ctx->io_lock);
	}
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

	psy_cfg.drv_data = ctx;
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
