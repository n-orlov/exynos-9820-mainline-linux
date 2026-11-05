// SPDX-License-Identifier: GPL-2.0
/*
 * Maxim MAX77705 USB Type-C / PD port controller ("CCIC")
 *
 * The Type-C and PD state machines run in the chip's own firmware. The host
 * sees status registers (CC state, orientation, data role, PS_RDY, VBUS) and
 * talks to the firmware through an opcode mailbox (AP_DATAOUT 0x21..0x41,
 * AP_DATAIN 0x51..0x71): one request at a time, the reply announced by
 * UIC_INT.APCmdResI. The firmware also does the Discover Identity / SVIDs /
 * Modes exchange with the partner and stores every result for the host to
 * read with opcode 0x4B; the host sends Enter Mode and the DisplayPort
 * Configure itself with opcode 0x48 and is told about the partner's replies,
 * the firmware's own DP Status Update and Attention messages by VDM_INT /
 * PD_INT bits.
 *
 * This driver registers a typec_port for the connector, follows the firmware
 * for the roles (usb_role_switch towards the USB controller, VBUS through
 * the charger's reverse boost regulator), reports the PD contract to the
 * charger's input current limit, and exposes the partner's DisplayPort
 * alternate mode so that the typec_displayport driver runs Enter / Configure
 * and feeds the DP bridge (orientation and mode switches) and the DRM
 * connector (OOB hotplug).
 *
 * Register and opcode layout from the vendor drivers/ccic/max77705_*.c
 * (LineageOS android_kernel_samsung_exynos9820).
 */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/usb/pd.h>
#include <linux/usb/pd_vdo.h>
#include <linux/usb/role.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/workqueue.h>

#define MAX77705_USBC_I2C_ADDR		0x25

/* registers */
#define REG_HW_REV			0x00
#define REG_FW_REV			0x01
#define REG_UIC_INT			0x02
#define REG_CC_INT			0x03
#define REG_PD_INT			0x04
#define REG_VDM_INT			0x05
#define REG_USBC_STATUS1		0x06
#define REG_USBC_STATUS2		0x07
#define REG_BC_STATUS			0x08
#define REG_FW_MINOR			0x09
#define REG_CC_STATUS0			0x0a
#define REG_CC_STATUS1			0x0b
#define REG_PD_STATUS0			0x0c
#define REG_PD_STATUS1			0x0d
#define REG_UIC_INT_M			0x0e
#define REG_CC_INT_M			0x0f
#define REG_PD_INT_M			0x10
#define REG_VDM_INT_M			0x11
#define REG_AP_DATAOUT0			0x21
#define REG_AP_DATAOUT32		0x41
#define REG_AP_DATAIN0			0x51
#define REG_MAX				0x71

/* status snapshot: REG_USBC_STATUS1..REG_PD_STATUS1 */
#define ST_STATUS1			0
#define ST_STATUS2			1
#define ST_BC				2
#define ST_FW_MINOR			3
#define ST_CC0				4
#define ST_CC1				5
#define ST_PD0				6
#define ST_PD1				7
#define ST_LEN				8

#define UIC_INT_APCMDRESI		BIT(7)
#define UIC_INT_SYSMSGI			BIT(6)
#define UIC_INT_VBUSDETI		BIT(5)

#define CC_INT_CCPINSTATI		BIT(3)
#define CC_INT_CCISTATI			BIT(2)
#define CC_INT_CCVCNSTATI		BIT(1)
#define CC_INT_CCSTATI			BIT(0)

#define PD_INT_PDMSGI			BIT(7)
#define PD_INT_PSRDYI			BIT(6)
#define PD_INT_DATAROLEI		BIT(5)
#define PD_INT_VDM_ATTENTION		BIT(4)
#define PD_INT_VDM_DP_CONFIGURE		BIT(3)
#define PD_INT_VDM_DP_STATUS		BIT(2)

#define VDM_INT_DISCOVER_ID		BIT(0)
#define VDM_INT_DISCOVER_SVIDS		BIT(1)
#define VDM_INT_DISCOVER_MODES		BIT(2)
#define VDM_INT_ENTER_MODE		BIT(3)

/* interrupt masks written at probe (1 = masked) */
#define UIC_INT_MASK			0x1f	/* APCmdRes, SYSMsg, VBUSDet */
#define CC_INT_MASK			0xf0	/* CCStat, CCVcnStat, CCIStat, CCPinStat */
#define PD_INT_MASK			0x03	/* all but SSAcc / FctId */
#define VDM_INT_MASK			0xf0	/* Identity, SVIDs, Modes, Enter Mode */

#define BC_STATUS_VBUSDET		BIT(7)

#define CC_STATUS0_CCSTAT		GENMASK(2, 0)
#define   CCSTAT_NONE			0
#define   CCSTAT_SINK			1
#define   CCSTAT_SOURCE			2
#define   CCSTAT_AUDIO			3
#define   CCSTAT_DEBUG			4
#define CC_STATUS0_VCONN		BIT(3)
#define CC_STATUS0_CCISTAT		GENMASK(5, 4)
#define   CCISTAT_500MA			1
#define   CCISTAT_1_5A			2
#define   CCISTAT_3_0A			3
#define CC_STATUS0_CCPINSTAT		GENMASK(7, 6)
#define   CCPIN_CC1			1
#define   CCPIN_CC2			2

#define CC_STATUS1_ALTMODE		BIT(0)

#define PD_STATUS1_PSRDY		BIT(4)
#define PD_STATUS1_DATAROLE_DFP		BIT(7)

/* opcodes */
#define OP_CTRL1_R			0x05
#define OP_CTRL1_W			0x06
#define OP_CURRENT_SRCCAP		0x30
#define OP_SWAP_REQUEST			0x37
#define   SWAP_REQUEST_DR		0x01
#define OP_VDM_SET_REQ			0x48
#define OP_VDM_GET_RESP			0x4b
#define   VDM_ID_IDENTITY		0x01
#define   VDM_ID_SVIDS			0x02
#define   VDM_ID_MODES			0x03
#define   VDM_ID_ENTER_MODE		0x04
#define   VDM_ID_EXIT_MODE		0x05
#define   VDM_ID_ATTENTION		0x06
#define   VDM_ID_DP_STATUS		0x10
#define   VDM_ID_DP_CONFIGURE		0x11
#define OP_SET_ALTERNATEMODE		0x55
#define   ALTMODE_SRCCAP_VDM		0x03

/* CTRL1 bits 5:0: D+/D- and the CC switches; 0x09 = both USB paths to the AP */
#define CTRL1_SWITCH_MASK		0x3f
#define CTRL1_SWITCH_USB		0x09

/* opcode 0x48: byte 0 */
#define VDM_REQ_NUM_OBJ(n)		((n) & 0x7)
#define VDM_REQ_CMD_TYPE		BIT(3)

#define MBOX_DATA_MAX			31
#define MBOX_TIMEOUT_MS			1000
#define MBOX_ECHO_POLLS			20
#define MBOX_ECHO_POLL_MS		10

#define ICL_DEFAULT_UA			500000
#define ICL_MAX_UA			3000000
#define POWER_PROBE_DELAY_MS		12000
#define POWER_PROBE_OFF_MS		1500
#define DISCOVERY_POLL_MS		2000
#define DISCOVERY_POLLS			4
#define ALTMODE_ENABLE_INTERVAL_MS	2000
#define ENTER_RETRY_MS			1000
#define ENTER_RETRIES			2

static bool send_status_update;
module_param(send_status_update, bool, 0644);
MODULE_PARM_DESC(send_status_update,
		 "send the DP Status Update VDM ourselves instead of relying on the firmware's");

static unsigned int poll_ms = 1000;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "status poll interval as a safety net for missed interrupts (0 = off)");

static bool power_probe = true;
module_param(power_probe, bool, 0644);
MODULE_PARM_DESC(power_probe,
		 "drop VBUS for 1.5 s after 12 s of an ambiguous attach to let a PD dock source");

struct max77705_usbc {
	struct device *dev;
	struct regmap *regmap;
	int irq;

	struct fwnode_handle *connector;
	struct typec_port *port;
	struct typec_altmode *port_alt[1];
	struct typec_partner *partner;
	struct typec_altmode *partner_alt;
	struct usb_pd_identity identity;
	struct usb_role_switch *role_sw;
	struct regulator *vbus;
	struct power_supply *charger;

	struct workqueue_struct *wq;
	struct work_struct event_work;
	struct delayed_work probe_work;
	struct delayed_work discover_work;
	struct delayed_work poll_work;
	struct delayed_work enter_retry_work;
	unsigned int enter_retries;

	/* mailbox: one transaction at a time, reply signalled from the IRQ */
	struct mutex mbox_lock;
	struct completion mbox_done;

	/* interrupt bits collected by the IRQ thread for the event work */
	spinlock_t ev_lock;
	u8 ev[4];
	bool poll_discovery;
	bool synth_exit_ack;

	/* DP Status Update from the firmware vs the request from typec_displayport */
	struct mutex alt_lock;
	bool enter_pending;
	u32 dp_status_hdr;
	u32 dp_status;
	bool dp_status_valid;
	bool dp_status_req;

	/* port state, event work only */
	u8 st[ST_LEN];
	bool attached;
	bool other;			/* audio/debug accessory or error state */
	enum typec_role pwr_role;
	enum typec_data_role data_role;
	bool role_set;
	enum typec_orientation orientation;
	enum typec_pwr_opmode opmode;
	bool pd;
	bool pdos_logged;
	bool vbus_on;
	bool probing;
	bool probed;
	bool ctrl1_fixed;
	bool identity_kicked;
	bool identity_ok;
	bool dp_svid;
	bool svids_ok;
	bool modes_ok;
	u32 dp_mode_vdo;
	unsigned int discovery_polls;
	int icl_ua;
	unsigned long altmode_sent;
};

/* ---------------------------------------------------------------------------
 * Mailbox
 */

static int usbc_mbox(struct max77705_usbc *u, u8 op, const u8 *data, size_t len,
		     u8 *reply, size_t rlen)
{
	u8 buf[MBOX_DATA_MAX + 1], rbuf[MBOX_DATA_MAX + 1];
	unsigned int i;
	int ret;

	if (len > MBOX_DATA_MAX || rlen > MBOX_DATA_MAX)
		return -EMSGSIZE;

	buf[0] = op;
	if (len)
		memcpy(&buf[1], data, len);

	guard(mutex)(&u->mbox_lock);

	reinit_completion(&u->mbox_done);
	ret = regmap_bulk_write(u->regmap, REG_AP_DATAOUT0, buf, len + 1);
	if (ret)
		return ret;
	if (len < MBOX_DATA_MAX) {
		ret = regmap_write(u->regmap, REG_AP_DATAOUT32, 0);
		if (ret)
			return ret;
	}

	if (!wait_for_completion_timeout(&u->mbox_done, msecs_to_jiffies(MBOX_TIMEOUT_MS)))
		dev_dbg(u->dev, "opcode %#x: no APCmdResI, polling the echo\n", op);

	for (i = 0; i < MBOX_ECHO_POLLS; i++) {
		ret = regmap_bulk_read(u->regmap, REG_AP_DATAIN0, rbuf, sizeof(rbuf));
		if (ret)
			return ret;
		if (rbuf[0] == op)
			break;
		msleep(MBOX_ECHO_POLL_MS);
	}
	if (rbuf[0] != op) {
		dev_warn(u->dev, "opcode %#x: reply echoes %#x\n", op, rbuf[0]);
		return -EIO;
	}
	if (reply)
		memcpy(reply, &rbuf[1], rlen);
	return 0;
}

static int usbc_mbox_vdm_resp(struct max77705_usbc *u, u8 id, u8 *resp)
{
	int ret;

	ret = usbc_mbox(u, OP_VDM_GET_RESP, &id, 1, resp, MBOX_DATA_MAX);
	if (ret)
		return ret;
	if (resp[0] != id) {
		dev_warn(u->dev, "VDM response %#x: reply id %#x\n", id, resp[0]);
		return -EIO;
	}
	return 0;
}

/*
 * 0x4B reply (after the echo): [0] id, [1..2] the firmware's copy of the PD
 * message header (object count in [1] bits 2:0, VDM header included), [3..6]
 * VDM header, [7..] VDOs. Returns the number of VDOs (header excluded); when
 * the count field is unusable, the maximum the message can carry.
 */
static int usbc_vdm_parse(const u8 *resp, u32 *hdr, u32 *vdo, unsigned int max_vdo)
{
	unsigned int nobj = resp[1] & 0x7, nvdo, i;

	*hdr = get_unaligned_le32(&resp[3]);
	nvdo = nobj ? min(nobj - 1, max_vdo) : max_vdo;
	for (i = 0; i < nvdo; i++)
		vdo[i] = get_unaligned_le32(&resp[7 + 4 * i]);
	return nvdo;
}

/*
 * Hand a partner reply to typec_displayport. Its work holds its lock while
 * it calls our ops, and refuses a reply (-EBUSY) until that returns: give it
 * a moment.
 */
static void usbc_deliver_vdm(struct max77705_usbc *u, u32 hdr, const u32 *vdo, int count)
{
	unsigned int i;
	int ret = 0;

	if (!u->port_alt[0] || !u->partner_alt)
		return;
	for (i = 0; i < 10; i++) {
		ret = typec_altmode_vdm(u->port_alt[0], hdr, vdo, count);
		if (ret != -EBUSY)
			break;
		msleep(20);
	}
	if (ret)
		dev_warn(u->dev, "VDM reply %#010x not taken: %d\n", hdr, ret);
}

/* Send a structured VDM to the partner: header plus VDOs (count includes the header). */
static int usbc_send_vdm(struct max77705_usbc *u, u32 hdr, const u32 *vdo, unsigned int count)
{
	u8 buf[1 + 4 * 7];
	unsigned int i;

	if (!count || count > 7)
		return -EINVAL;
	buf[0] = VDM_REQ_NUM_OBJ(count) | VDM_REQ_CMD_TYPE;
	put_unaligned_le32(hdr, &buf[1]);
	for (i = 1; i < count; i++)
		put_unaligned_le32(vdo[i - 1], &buf[1 + 4 * i]);
	dev_dbg(u->dev, "VDM request: hdr %#010x, %u objects\n", hdr, count);
	return usbc_mbox(u, OP_VDM_SET_REQ, buf, 1 + 4 * count, NULL, 0);
}

static int usbc_svdm_version(struct max77705_usbc *u)
{
	int ver = typec_get_negotiated_svdm_version(u->port);

	return ver < 0 ? SVDM_VER_1_0 : ver;
}

/* ---------------------------------------------------------------------------
 * Firmware housekeeping: the alternate mode feature and the USB switch
 */

static void usbc_enable_altmode(struct max77705_usbc *u)
{
	u8 mode = ALTMODE_SRCCAP_VDM, reply;
	int ret;

	if (u->st[ST_CC1] & CC_STATUS1_ALTMODE)
		return;
	if (u->altmode_sent &&
	    time_before(jiffies, u->altmode_sent + msecs_to_jiffies(ALTMODE_ENABLE_INTERVAL_MS)))
		return;
	u->altmode_sent = jiffies;
	ret = usbc_mbox(u, OP_SET_ALTERNATEMODE, &mode, 1, &reply, 1);
	dev_info(u->dev, "alternate mode feature enabled: %d (reply %#x)\n", ret, reply);
}

/*
 * After a warm reboot the firmware can leave the D+/D- switches open (CTRL1
 * 0x3f): no USB at all. Route both to the AP.
 */
static void usbc_fix_usb_switch(struct max77705_usbc *u)
{
	u8 val, nval;
	int ret;

	ret = usbc_mbox(u, OP_CTRL1_R, NULL, 0, &val, 1);
	if (ret) {
		dev_warn(u->dev, "CTRL1 read failed: %d\n", ret);
		return;
	}
	if ((val & CTRL1_SWITCH_MASK) == CTRL1_SWITCH_USB)
		return;
	nval = (val & ~CTRL1_SWITCH_MASK) | CTRL1_SWITCH_USB;
	ret = usbc_mbox(u, OP_CTRL1_W, &nval, 1, NULL, 0);
	dev_info(u->dev, "CTRL1 %#x -> %#x (USB switches to the AP): %d\n", val, nval, ret);
}

/* ---------------------------------------------------------------------------
 * VBUS, roles, input current
 */

static void usbc_set_vbus(struct max77705_usbc *u, bool on)
{
	int ret;

	if (!u->vbus || on == u->vbus_on)
		return;
	ret = on ? regulator_enable(u->vbus) : regulator_disable(u->vbus);
	if (ret) {
		dev_err(u->dev, "VBUS %s failed: %d\n", on ? "on" : "off", ret);
		return;
	}
	u->vbus_on = on;
	dev_info(u->dev, "VBUS source %s\n", on ? "on" : "off");
}

static void usbc_set_icl(struct max77705_usbc *u, int ua)
{
	union power_supply_propval val = { .intval = ua };
	int ret;

	if (!u->charger || ua == u->icl_ua)
		return;
	ret = power_supply_set_property(u->charger, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &val);
	if (ret) {
		dev_warn(u->dev, "charger input current limit %d uA: %d\n", ua, ret);
		return;
	}
	u->icl_ua = ua;
	dev_info(u->dev, "charger input current limit %d mA\n", ua / 1000);
}

static void usbc_set_roles(struct max77705_usbc *u, enum typec_role pwr,
			   enum typec_data_role data)
{
	enum usb_role role;
	int ret;

	if (pwr != u->pwr_role || !u->role_set) {
		typec_set_pwr_role(u->port, pwr);
		u->pwr_role = pwr;
	}
	if (data == u->data_role && u->role_set)
		return;
	role = data == TYPEC_HOST ? USB_ROLE_HOST : USB_ROLE_DEVICE;
	ret = usb_role_switch_set_role(u->role_sw, role);
	if (ret)
		dev_err(u->dev, "USB role %s: %d\n", usb_role_string(role), ret);
	typec_set_data_role(u->port, data);
	u->data_role = data;
	u->role_set = true;
	dev_info(u->dev, "roles: %s, %s\n", pwr == TYPEC_SOURCE ? "source" : "sink",
		 data == TYPEC_HOST ? "host (DFP)" : "device (UFP)");
}

/* ---------------------------------------------------------------------------
 * PD contract: the current PDO and the source capabilities (opcode 0x30)
 */

static void usbc_update_contract(struct max77705_usbc *u)
{
	u8 r[MBOX_DATA_MAX];
	unsigned int n, sel, i;
	int ret, icl = 0;

	ret = usbc_mbox(u, OP_CURRENT_SRCCAP, NULL, 0, r, sizeof(r));
	if (ret) {
		dev_warn(u->dev, "source capabilities: %d\n", ret);
		return;
	}
	n = min_t(unsigned int, r[0] & 0x7, 7);
	sel = (r[0] >> 3) & 0x7;
	for (i = 0; i < n; i++) {
		u32 pdo = get_unaligned_le32(&r[1 + 4 * i]);

		if (pdo_type(pdo) == PDO_TYPE_FIXED) {
			if (!u->pdos_logged)
				dev_info(u->dev, "PDO %u%s: fixed %u mV %u mA\n", i + 1,
					 i + 1 == sel ? " (current)" : "", pdo_fixed_voltage(pdo),
					 pdo_max_current(pdo));
			if (i + 1 == sel)
				icl = pdo_max_current(pdo) * 1000;
		} else if (!u->pdos_logged) {
			dev_info(u->dev, "PDO %u%s: %#010x\n", i + 1,
				 i + 1 == sel ? " (current)" : "", pdo);
		}
	}
	u->pdos_logged = true;
	if (icl)
		usbc_set_icl(u, min(icl, ICL_MAX_UA));
}

/* ---------------------------------------------------------------------------
 * Partner, discovery results and the DisplayPort alternate mode
 */

static void usbc_deliver_dp_status(struct max77705_usbc *u)
{
	u32 hdr, status;

	scoped_guard(mutex, &u->alt_lock) {
		if (!u->dp_status_req || !u->dp_status_valid)
			return;
		u->dp_status_req = false;
		hdr = u->dp_status_hdr;
		status = u->dp_status;
	}
	if (PD_VDO_CMD(hdr) != DP_CMD_STATUS_UPDATE || PD_VDO_CMDT(hdr) != CMDT_RSP_ACK)
		hdr = VDO(USB_TYPEC_DP_SID, 1, usbc_svdm_version(u), DP_CMD_STATUS_UPDATE) |
		      VDO_OPOS(USB_TYPEC_DP_MODE) | VDO_CMDT(CMDT_RSP_ACK);
	dev_dbg(u->dev, "DP status %#010x -> typec_displayport\n", status);
	usbc_deliver_vdm(u, hdr, &status, 2);
}

static int usbc_read_identity(struct max77705_usbc *u)
{
	u8 r[MBOX_DATA_MAX];
	u32 hdr, vdo[6];
	int n;

	if (usbc_mbox_vdm_resp(u, VDM_ID_IDENTITY, r))
		return -EIO;
	n = usbc_vdm_parse(r, &hdr, vdo, ARRAY_SIZE(vdo));
	if (PD_VDO_CMD(hdr) != CMD_DISCOVER_IDENT || PD_VDO_CMDT(hdr) != CMDT_RSP_ACK || n < 3 ||
	    !PD_IDH_VID(vdo[0]))
		return -ENODATA;

	u->identity.id_header = vdo[0];
	u->identity.cert_stat = vdo[1];
	u->identity.product = vdo[2];
	memcpy(u->identity.vdo, &vdo[3], sizeof(u32) * min(n - 3, 3));
	u->identity_ok = true;
	if (u->partner) {
		typec_partner_set_identity(u->partner);
		typec_partner_set_svdm_version(u->partner, PD_VDO_SVDM_VER(hdr) ?
					       SVDM_VER_2_0 : SVDM_VER_1_0);
		/*
		 * The firmware does not report the negotiated spec revision.
		 * Structured VDM 2.x only exists from PD 3.0 on, and a PD 3.0
		 * port answers a PD 2.0 partner with SVDM 1.0: good enough for
		 * usb_power_delivery_revision.
		 */
		typec_partner_set_pd_revision(u->partner, PD_VDO_SVDM_VER(hdr) ? 0x0300 : 0x0200);
	}
	dev_info(u->dev, "partner: VID %04x PID %04x (ID header %#010x)\n",
		 PD_IDH_VID(vdo[0]), PD_PRODUCT_PID(vdo[2]), vdo[0]);
	return 0;
}

static int usbc_read_svids(struct max77705_usbc *u)
{
	u8 r[MBOX_DATA_MAX];
	u32 hdr, vdo[6];
	int n, i;

	if (usbc_mbox_vdm_resp(u, VDM_ID_SVIDS, r))
		return -EIO;
	n = usbc_vdm_parse(r, &hdr, vdo, ARRAY_SIZE(vdo));
	if (PD_VDO_CMD(hdr) != CMD_DISCOVER_SVID || PD_VDO_CMDT(hdr) != CMDT_RSP_ACK)
		return -ENODATA;
	u->dp_svid = false;
	for (i = 0; i < n; i++) {
		u16 a = vdo[i] >> 16, b = vdo[i] & 0xffff;

		if (a == USB_TYPEC_DP_SID || b == USB_TYPEC_DP_SID)
			u->dp_svid = true;
		if (a)
			dev_info(u->dev, "partner SVID %04x\n", a);
		if (b)
			dev_info(u->dev, "partner SVID %04x\n", b);
	}
	u->svids_ok = true;
	return 0;
}

static int usbc_read_modes(struct max77705_usbc *u)
{
	u8 r[MBOX_DATA_MAX];
	u32 hdr, vdo[6];
	int n;

	if (usbc_mbox_vdm_resp(u, VDM_ID_MODES, r))
		return -EIO;
	n = usbc_vdm_parse(r, &hdr, vdo, 1);
	if (PD_VDO_CMD(hdr) != CMD_DISCOVER_MODES || PD_VDO_CMDT(hdr) != CMDT_RSP_ACK || n < 1)
		return -ENODATA;
	if (PD_VDO_VID(hdr) != USB_TYPEC_DP_SID) {
		dev_info(u->dev, "modes of SVID %04x: %#010x (ignored)\n", PD_VDO_VID(hdr), vdo[0]);
		return -ENODATA;
	}
	u->dp_mode_vdo = vdo[0];
	u->modes_ok = true;
	dev_info(u->dev, "partner DP mode VDO %#010x: %s, %s, DFP_D pins %#x, UFP_D pins %#x\n",
		 vdo[0],
		 DP_CAP_CAPABILITY(vdo[0]) == DP_CAP_UFP_D ? "UFP_D" :
		 DP_CAP_CAPABILITY(vdo[0]) == DP_CAP_DFP_D ? "DFP_D" : "DFP_D+UFP_D",
		 vdo[0] & DP_CAP_RECEPTACLE ? "receptacle" : "captive cable",
		 (unsigned int)DP_CAP_DFP_D_PIN_ASSIGN(vdo[0]),
		 (unsigned int)DP_CAP_UFP_D_PIN_ASSIGN(vdo[0]));
	return 0;
}

static void usbc_register_dp_altmode(struct max77705_usbc *u)
{
	struct typec_altmode_desc desc = {
		.svid = USB_TYPEC_DP_SID,
		.mode = USB_TYPEC_DP_MODE,
		.vdo = u->dp_mode_vdo,
	};

	if (u->partner_alt || !u->partner || !u->dp_svid || !u->modes_ok)
		return;
	if (u->data_role != TYPEC_HOST) {
		dev_info(u->dev, "partner has DP, but we are UFP: not registering the mode\n");
		return;
	}
	typec_partner_set_num_altmodes(u->partner, 1);
	u->partner_alt = typec_partner_register_altmode(u->partner, &desc);
	if (IS_ERR(u->partner_alt)) {
		dev_err(u->dev, "partner DP altmode: %pe\n", u->partner_alt);
		u->partner_alt = NULL;
		return;
	}
	dev_info(u->dev, "partner DisplayPort alternate mode registered\n");
}

/* Enter Mode / DP Configure replies and Attention from the partner */
static void usbc_forward_vdm(struct max77705_usbc *u, u8 id)
{
	u8 r[MBOX_DATA_MAX];
	u32 hdr, vdo[6];
	int n;

	if (usbc_mbox_vdm_resp(u, id, r))
		return;
	n = usbc_vdm_parse(r, &hdr, vdo, id == VDM_ID_ENTER_MODE ? 0 : 1);
	if (!hdr || PD_VDO_VID(hdr) != USB_TYPEC_DP_SID) {
		dev_dbg(u->dev, "VDM %#x: nothing for DP (hdr %#010x)\n", id, hdr);
		return;
	}
	dev_dbg(u->dev, "VDM %#x: hdr %#010x cmd %u type %u, %d VDOs%s %#010x\n", id, hdr,
		(unsigned int)PD_VDO_CMD(hdr), (unsigned int)PD_VDO_CMDT(hdr), n, n ? ", VDO" : "", n ? vdo[0] : 0);

	switch (id) {
	case VDM_ID_ENTER_MODE:
		scoped_guard(mutex, &u->alt_lock)
			u->enter_pending = false;
		cancel_delayed_work(&u->enter_retry_work);
		usbc_deliver_vdm(u, hdr, vdo, n + 1);
		return;
	case VDM_ID_DP_STATUS:
		if (n < 1)
			return;
		scoped_guard(mutex, &u->alt_lock) {
			u->dp_status_hdr = hdr;
			u->dp_status = vdo[0];
			u->dp_status_valid = true;
		}
		dev_info(u->dev, "DP status %#010x: HPD %d%s, pins %s\n", vdo[0],
			 !!(vdo[0] & DP_STATUS_HPD_STATE), vdo[0] & DP_STATUS_IRQ_HPD ? " IRQ" : "",
			 vdo[0] & DP_STATUS_PREFER_MULTI_FUNC ? "multi-function" : "DP only");
		usbc_deliver_dp_status(u);
		break;
	case VDM_ID_ATTENTION:
		if (n < 1)
			return;
		dev_info(u->dev, "DP attention %#010x: HPD %d%s\n", vdo[0],
			 !!(vdo[0] & DP_STATUS_HPD_STATE), vdo[0] & DP_STATUS_IRQ_HPD ? " IRQ" : "");
		scoped_guard(mutex, &u->alt_lock) {
			u->dp_status = vdo[0];
			u->dp_status_valid = true;
		}
		if (u->partner_alt && u->port_alt[0])
			typec_altmode_attention(u->port_alt[0], vdo[0]);
		break;
	default:
		usbc_deliver_vdm(u, hdr, vdo, n + 1);
		break;
	}
}

static void usbc_handle_vdm(struct max77705_usbc *u, const u8 *ev, bool poll)
{
	if ((ev[3] & VDM_INT_DISCOVER_ID) || (poll && !u->identity_ok))
		usbc_read_identity(u);
	if ((ev[3] & VDM_INT_DISCOVER_SVIDS) || (poll && !u->svids_ok))
		usbc_read_svids(u);
	if ((ev[3] & VDM_INT_DISCOVER_MODES) || (poll && u->dp_svid && !u->modes_ok))
		usbc_read_modes(u);
	usbc_register_dp_altmode(u);

	if (ev[3] & VDM_INT_ENTER_MODE)
		usbc_forward_vdm(u, VDM_ID_ENTER_MODE);
	if (ev[2] & PD_INT_VDM_DP_STATUS)
		usbc_forward_vdm(u, VDM_ID_DP_STATUS);
	if (ev[2] & PD_INT_VDM_DP_CONFIGURE)
		usbc_forward_vdm(u, VDM_ID_DP_CONFIGURE);
	if (ev[2] & PD_INT_VDM_ATTENTION)
		usbc_forward_vdm(u, VDM_ID_ATTENTION);
	usbc_deliver_dp_status(u);

	if (u->synth_exit_ack) {
		u32 hdr = VDO(USB_TYPEC_DP_SID, 1, usbc_svdm_version(u), CMD_EXIT_MODE) |
			  VDO_OPOS(USB_TYPEC_DP_MODE) | VDO_CMDT(CMDT_RSP_ACK);

		u->synth_exit_ack = false;
		usbc_deliver_vdm(u, hdr, NULL, 1);
	}

	/* the firmware's discovery may have run before our masks were open */
	if (poll)
		u->discovery_polls++;
	if (u->data_role == TYPEC_HOST && !u->modes_ok && !(u->svids_ok && !u->dp_svid) &&
	    u->discovery_polls < DISCOVERY_POLLS && !delayed_work_pending(&u->discover_work))
		queue_delayed_work(u->wq, &u->discover_work, msecs_to_jiffies(DISCOVERY_POLL_MS));
}

/* ---------------------------------------------------------------------------
 * Attach / detach
 */

static void usbc_attach(struct max77705_usbc *u)
{
	struct typec_partner_desc desc = {
		.accessory = TYPEC_ACCESSORY_NONE,
		.identity = &u->identity,
	};

	u->attached = true;
	memset(&u->identity, 0, sizeof(u->identity));
	u->partner = typec_register_partner(u->port, &desc);
	if (IS_ERR(u->partner)) {
		dev_err(u->dev, "partner: %pe\n", u->partner);
		u->partner = NULL;
	}
	u->role_set = false;
	u->discovery_polls = 0;
	dev_info(u->dev, "attached (CC_STATUS0 %#x, PD_STATUS1 %#x, BC_STATUS %#x)\n",
		 u->st[ST_CC0], u->st[ST_PD1], u->st[ST_BC]);
}

static void usbc_detach(struct max77705_usbc *u)
{
	cancel_delayed_work(&u->probe_work);
	cancel_delayed_work(&u->discover_work);

	if (u->partner_alt) {
		typec_unregister_altmode(u->partner_alt);
		u->partner_alt = NULL;
	}
	if (u->partner) {
		typec_unregister_partner(u->partner);
		u->partner = NULL;
	}
	typec_set_mode(u->port, TYPEC_STATE_SAFE);
	usbc_set_vbus(u, false);
	usb_role_switch_set_role(u->role_sw, USB_ROLE_NONE);
	typec_set_data_role(u->port, TYPEC_DEVICE);
	typec_set_pwr_role(u->port, TYPEC_SINK);
	typec_set_pwr_opmode(u->port, TYPEC_PWR_MODE_USB);
	typec_set_orientation(u->port, TYPEC_ORIENTATION_NONE);
	typec_set_mode(u->port, TYPEC_STATE_USB);
	usbc_set_icl(u, ICL_DEFAULT_UA);

	cancel_delayed_work(&u->enter_retry_work);
	scoped_guard(mutex, &u->alt_lock) {
		u->dp_status_valid = false;
		u->dp_status_req = false;
		u->enter_pending = false;
	}
	u->attached = false;
	u->pd = false;
	u->pdos_logged = false;
	u->probed = false;
	u->probing = false;
	u->ctrl1_fixed = false;
	u->identity_kicked = false;
	u->identity_ok = false;
	u->svids_ok = false;
	u->dp_svid = false;
	u->modes_ok = false;
	u->role_set = false;
	u->pwr_role = TYPEC_SINK;
	u->data_role = TYPEC_DEVICE;
	u->orientation = TYPEC_ORIENTATION_NONE;
	u->opmode = TYPEC_PWR_MODE_USB;
	dev_info(u->dev, "detached\n");
}

static void usbc_update_cc(struct max77705_usbc *u, const u8 *ev)
{
	u8 cc0 = u->st[ST_CC0], pd1 = u->st[ST_PD1];
	unsigned int ccstat = FIELD_GET(CC_STATUS0_CCSTAT, cc0);
	unsigned int pin = FIELD_GET(CC_STATUS0_CCPINSTAT, cc0);
	unsigned int rp = FIELD_GET(CC_STATUS0_CCISTAT, cc0);
	enum typec_orientation orientation;
	enum typec_pwr_opmode opmode;
	enum typec_data_role data;
	enum typec_role pwr;
	bool attached;

	switch (ccstat) {
	case CCSTAT_SINK:
	case CCSTAT_SOURCE:
		attached = true;
		break;
	case CCSTAT_NONE:
		/*
		 * An unpowered dock shows up as CCStat 0 with a CC pin and
		 * VCONN active (0x48): a sink waiting for VBUS from us.
		 */
		attached = pin != 0 || (cc0 & CC_STATUS0_VCONN);
		break;
	default:
		if (!u->other)
			dev_info(u->dev, "CC state %u (accessory/error), CC_STATUS0 %#x\n",
				 ccstat, cc0);
		u->other = true;
		usbc_set_vbus(u, false);
		return;
	}
	u->other = false;

	if (!attached) {
		if (u->attached)
			usbc_detach(u);
		return;
	}
	if (!u->attached)
		usbc_attach(u);

	orientation = pin == CCPIN_CC2 ? TYPEC_ORIENTATION_REVERSE :
		      pin == CCPIN_CC1 ? TYPEC_ORIENTATION_NORMAL : u->orientation;
	if (orientation != u->orientation) {
		typec_set_orientation(u->port, orientation);
		u->orientation = orientation;
		dev_info(u->dev, "orientation %s\n",
			 orientation == TYPEC_ORIENTATION_REVERSE ? "reverse (CC2)" : "normal (CC1)");
	}

	if (ccstat == CCSTAT_SINK) {
		pwr = TYPEC_SINK;
		data = pd1 & PD_STATUS1_DATAROLE_DFP ? TYPEC_HOST : TYPEC_DEVICE;
	} else {
		pwr = TYPEC_SOURCE;
		data = TYPEC_HOST;
	}

	/* never drive 5 V into a partner that is sourcing */
	usbc_set_vbus(u, pwr == TYPEC_SOURCE && !u->probing);

	if (!u->ctrl1_fixed) {
		usbc_fix_usb_switch(u);
		u->ctrl1_fixed = true;
	}
	usbc_set_roles(u, pwr, data);

	if (pwr == TYPEC_SINK && !u->pd) {
		switch (rp) {
		case CCISTAT_1_5A:
			opmode = TYPEC_PWR_MODE_1_5A;
			usbc_set_icl(u, 1500000);
			break;
		case CCISTAT_3_0A:
			opmode = TYPEC_PWR_MODE_3_0A;
			usbc_set_icl(u, 3000000);
			break;
		default:
			opmode = TYPEC_PWR_MODE_USB;
			usbc_set_icl(u, ICL_DEFAULT_UA);
			break;
		}
		if (opmode != u->opmode) {
			typec_set_pwr_opmode(u->port, opmode);
			u->opmode = opmode;
		}
	}

	if (power_probe && pwr == TYPEC_SOURCE && ccstat == CCSTAT_NONE && !u->probed &&
	    !delayed_work_pending(&u->probe_work))
		queue_delayed_work(u->wq, &u->probe_work, msecs_to_jiffies(POWER_PROBE_DELAY_MS));

	/* sink + DFP (a powered dock after the firmware's DR_Swap): we start the discovery */
	if (pwr == TYPEC_SINK && data == TYPEC_HOST && !u->identity_kicked) {
		u32 hdr = VDO(USB_SID_PD, 1, usbc_svdm_version(u), CMD_DISCOVER_IDENT);

		u->identity_kicked = true;
		usbc_send_vdm(u, hdr, NULL, 1);
	}
}

static void usbc_update_pd(struct max77705_usbc *u, const u8 *ev)
{
	bool psrdy = u->st[ST_PD1] & PD_STATUS1_PSRDY;

	if (!u->attached)
		return;
	if (psrdy && !u->pd) {
		u->pd = true;
		typec_set_pwr_opmode(u->port, TYPEC_PWR_MODE_PD);
		u->opmode = TYPEC_PWR_MODE_PD;
		dev_info(u->dev, "PD contract (PS_RDY), PD_STATUS0 %#x\n", u->st[ST_PD0]);
	}
	if (u->pd && u->pwr_role == TYPEC_SINK && ((ev[2] & PD_INT_PSRDYI) || !u->icl_ua))
		usbc_update_contract(u);
}

static void usbc_event_work(struct work_struct *work)
{
	struct max77705_usbc *u = container_of(work, struct max77705_usbc, event_work);
	bool poll;
	u8 ev[4];
	int ret;

	scoped_guard(spinlock_irqsave, &u->ev_lock) {
		memcpy(ev, u->ev, sizeof(ev));
		memset(u->ev, 0, sizeof(u->ev));
		poll = u->poll_discovery;
		u->poll_discovery = false;
	}

	ret = regmap_bulk_read(u->regmap, REG_USBC_STATUS1, u->st, ST_LEN);
	if (ret) {
		dev_err(u->dev, "status read failed: %d\n", ret);
		return;
	}
	dev_dbg(u->dev, "events %02x %02x %02x %02x, status %*ph\n", ev[0], ev[1], ev[2], ev[3],
		ST_LEN, u->st);

	if (ev[0] & UIC_INT_SYSMSGI)
		dev_info(u->dev, "system message %#x\n", u->st[ST_STATUS2]);

	usbc_enable_altmode(u);
	usbc_update_cc(u, ev);
	usbc_update_pd(u, ev);
	if (u->attached && u->port_alt[0])
		usbc_handle_vdm(u, ev, poll);
}

static void usbc_discover_work(struct work_struct *work)
{
	struct max77705_usbc *u = container_of(work, struct max77705_usbc, discover_work.work);

	scoped_guard(spinlock_irqsave, &u->ev_lock)
		u->poll_discovery = true;
	queue_work(u->wq, &u->event_work);
}

/*
 * Observed with a PD dock plugged in unpowered first: it only offers VBUS
 * after our 5 V went away once. One probe per attach.
 */
static void usbc_probe_work(struct work_struct *work)
{
	struct max77705_usbc *u = container_of(work, struct max77705_usbc, probe_work.work);
	unsigned int cc0, bc;

	if (!u->attached || u->pwr_role != TYPEC_SOURCE || u->probed)
		return;
	if (regmap_read(u->regmap, REG_CC_STATUS0, &cc0) ||
	    FIELD_GET(CC_STATUS0_CCSTAT, cc0) != CCSTAT_NONE)
		return;
	u->probed = true;
	u->probing = true;
	dev_info(u->dev, "power probe: VBUS off for %d ms\n", POWER_PROBE_OFF_MS);
	usbc_set_vbus(u, false);
	msleep(POWER_PROBE_OFF_MS);
	if (regmap_read(u->regmap, REG_BC_STATUS, &bc) || regmap_read(u->regmap, REG_CC_STATUS0, &cc0))
		bc = cc0 = 0;
	if ((bc & BC_STATUS_VBUSDET) || FIELD_GET(CC_STATUS0_CCSTAT, cc0) == CCSTAT_SINK)
		dev_info(u->dev, "power probe: partner sources VBUS (BC %#x CC0 %#x)\n", bc, cc0);
	else
		dev_info(u->dev, "power probe: no VBUS from the partner (BC %#x CC0 %#x)\n", bc, cc0);
	u->probing = false;
	queue_work(u->wq, &u->event_work);
}

/* Read (and clear) the four interrupt registers; true when there is something to handle. */
static bool usbc_collect_events(struct max77705_usbc *u)
{
	u8 ints[4];
	int ret;

	ret = regmap_bulk_read(u->regmap, REG_UIC_INT, ints, sizeof(ints));
	if (ret) {
		dev_err_ratelimited(u->dev, "interrupt read failed: %d\n", ret);
		return false;
	}
	if (ints[0] & UIC_INT_APCMDRESI)
		complete(&u->mbox_done);
	ints[0] &= ~UIC_INT_APCMDRESI;
	if (!(ints[0] | ints[1] | ints[2] | ints[3]))
		return false;

	scoped_guard(spinlock_irqsave, &u->ev_lock) {
		u->ev[0] |= ints[0];
		u->ev[1] |= ints[1];
		u->ev[2] |= ints[2];
		u->ev[3] |= ints[3];
	}
	return true;
}

static irqreturn_t usbc_irq_thread(int irq, void *data)
{
	struct max77705_usbc *u = data;

	if (usbc_collect_events(u))
		queue_work(u->wq, &u->event_work);
	return IRQ_HANDLED;
}

/*
 * Safety net: a missed interrupt (the chip's masks, the shared PMIC line)
 * must not leave the port in a stale state. Picks up pending interrupt bits
 * and status changes.
 */
static void usbc_poll_work(struct work_struct *work)
{
	struct max77705_usbc *u = container_of(work, struct max77705_usbc, poll_work.work);
	u8 st[ST_LEN];
	bool run;

	run = usbc_collect_events(u);
	if (!regmap_bulk_read(u->regmap, REG_USBC_STATUS1, st, ST_LEN) &&
	    (st[ST_BC] != u->st[ST_BC] || st[ST_CC0] != u->st[ST_CC0] ||
	     st[ST_CC1] != u->st[ST_CC1] || st[ST_PD1] != u->st[ST_PD1]))
		run = true;
	if (run) {
		dev_dbg(u->dev, "poll: pending work (status %*ph)\n", ST_LEN, st);
		queue_work(u->wq, &u->event_work);
	}
	if (poll_ms)
		queue_delayed_work(u->wq, &u->poll_work, msecs_to_jiffies(poll_ms));
}

/* ---------------------------------------------------------------------------
 * Type-C class operations
 */

static int usbc_dr_set(struct typec_port *port, enum typec_data_role role)
{
	struct max77705_usbc *u = typec_get_drvdata(port);
	u8 req = SWAP_REQUEST_DR;

	if (!u->attached)
		return -ENOTCONN;
	if (role == u->data_role)
		return 0;
	/* the firmware does the DR_Swap; the DataRole interrupt reports the result */
	return usbc_mbox(u, OP_SWAP_REQUEST, &req, 1, NULL, 0);
}

static const struct typec_operations usbc_typec_ops = {
	.dr_set = usbc_dr_set,
};

/*
 * Seen with the dock left in DP mode by the previous boot (the CCIC firmware
 * keeps its state across the AP's reboot): an Enter Mode gets no result at all.
 * After an Exit Mode the next Enter is answered. So when the result does not
 * come, leave the mode and enter again, twice at most.
 */
static int usbc_send_enter(struct max77705_usbc *u)
{
	u32 hdr = VDO(USB_TYPEC_DP_SID, 1, usbc_svdm_version(u), CMD_ENTER_MODE) |
		  VDO_OPOS(USB_TYPEC_DP_MODE);

	scoped_guard(mutex, &u->alt_lock) {
		u->dp_status_valid = false;
		u->enter_pending = true;
	}
	mod_delayed_work(u->wq, &u->enter_retry_work, msecs_to_jiffies(ENTER_RETRY_MS));
	return usbc_send_vdm(u, hdr, NULL, 1);
}

static void usbc_enter_retry_work(struct work_struct *work)
{
	struct max77705_usbc *u = container_of(work, struct max77705_usbc, enter_retry_work.work);
	u32 hdr = VDO(USB_TYPEC_DP_SID, 1, usbc_svdm_version(u), CMD_EXIT_MODE) |
		  VDO_OPOS(USB_TYPEC_DP_MODE);

	scoped_guard(mutex, &u->alt_lock)
		if (!u->enter_pending)
			return;
	if (!u->attached || !u->partner_alt || u->enter_retries >= ENTER_RETRIES) {
		dev_warn(u->dev, "DP Enter Mode: no result (%u retries)\n", u->enter_retries);
		return;
	}
	u->enter_retries++;
	dev_info(u->dev, "DP Enter Mode unanswered: Exit Mode, then again (%u)\n", u->enter_retries);
	usbc_send_vdm(u, hdr, NULL, 1);
	msleep(100);
	usbc_send_enter(u);
}

/* port altmode ops: called by typec_displayport on the partner's DP mode */

static struct max77705_usbc *alt_to_usbc(struct typec_altmode *alt)
{
	return typec_get_drvdata(typec_altmode2port(alt));
}

static int usbc_alt_enter(struct typec_altmode *alt, u32 *vdo)
{
	struct max77705_usbc *u = alt_to_usbc(alt);

	/* the partner altmode's driver may run before typec_partner_register_altmode() returned */
	dev_info(u->dev, "DP Enter Mode\n");
	u->enter_retries = 0;
	return usbc_send_enter(u);
}

static int usbc_alt_exit(struct typec_altmode *alt)
{
	struct max77705_usbc *u = alt_to_usbc(alt);
	u32 hdr = VDO(alt->svid, 1, usbc_svdm_version(u), CMD_EXIT_MODE) |
		  VDO_OPOS(USB_TYPEC_DP_MODE);
	int ret;

	dev_info(u->dev, "DP Exit Mode\n");
	scoped_guard(mutex, &u->alt_lock) {
		u->dp_status_valid = false;
		u->dp_status_req = false;
		u->enter_pending = false;
	}
	cancel_delayed_work(&u->enter_retry_work);
	ret = usbc_send_vdm(u, hdr, NULL, 1);
	/* the firmware reports no Exit Mode result: acknowledge it ourselves */
	scoped_guard(spinlock_irqsave, &u->ev_lock)
		u->synth_exit_ack = true;
	queue_work(u->wq, &u->event_work);
	return ret;
}

static int usbc_alt_vdm(struct typec_altmode *alt, const u32 hdr, const u32 *vdo, int count)
{
	struct max77705_usbc *u = alt_to_usbc(alt);

	if (PD_VDO_CMD(hdr) == DP_CMD_STATUS_UPDATE && !send_status_update) {
		/* the firmware sends it after Enter Mode; answer from its result */
		scoped_guard(mutex, &u->alt_lock)
			u->dp_status_req = true;
		queue_work(u->wq, &u->event_work);
		return 0;
	}
	if (PD_VDO_CMD(hdr) == DP_CMD_CONFIGURE && count >= 2)
		dev_info(u->dev, "DP Configure %#010x: pin assignment %#lx\n", vdo[0],
			 DP_CONF_GET_PIN_ASSIGN(vdo[0]));
	return usbc_send_vdm(u, hdr, vdo, count);
}

static const struct typec_altmode_ops usbc_altmode_ops = {
	.enter = usbc_alt_enter,
	.exit = usbc_alt_exit,
	.vdm = usbc_alt_vdm,
};

/* ---------------------------------------------------------------------------
 * sysfs: raw status for bring-up
 */

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct max77705_usbc *u = dev_get_drvdata(dev);
	u8 st[ST_LEN], m[4];
	int ret;

	ret = regmap_bulk_read(u->regmap, REG_USBC_STATUS1, st, ST_LEN);
	if (ret)
		return ret;
	ret = regmap_bulk_read(u->regmap, REG_UIC_INT_M, m, 4);
	if (ret)
		return ret;
	return sysfs_emit(buf,
			  "USBC_STATUS1 %#04x USBC_STATUS2 %#04x BC_STATUS %#04x (VBUS %u)\n"
			  "CC_STATUS0 %#04x (CCStat %lu VCONN %lu Rp %lu CCPin %lu) CC_STATUS1 %#04x (altmode %u)\n"
			  "PD_STATUS0 %#04x PD_STATUS1 %#04x (DFP %u PS_RDY %u)\n"
			  "masks UIC %#04x CC %#04x PD %#04x VDM %#04x\n"
			  "attached %d pd %d vbus %d icl %d uA role %s/%s dp_svid %d modes %#010x altmode %s\n",
			  st[ST_STATUS1], st[ST_STATUS2], st[ST_BC], !!(st[ST_BC] & BC_STATUS_VBUSDET),
			  st[ST_CC0], FIELD_GET(CC_STATUS0_CCSTAT, st[ST_CC0]),
			  FIELD_GET(CC_STATUS0_VCONN, st[ST_CC0]),
			  FIELD_GET(CC_STATUS0_CCISTAT, st[ST_CC0]),
			  FIELD_GET(CC_STATUS0_CCPINSTAT, st[ST_CC0]),
			  st[ST_CC1], !!(st[ST_CC1] & CC_STATUS1_ALTMODE),
			  st[ST_PD0], st[ST_PD1], !!(st[ST_PD1] & PD_STATUS1_DATAROLE_DFP),
			  !!(st[ST_PD1] & PD_STATUS1_PSRDY),
			  m[0], m[1], m[2], m[3],
			  u->attached, u->pd, u->vbus_on, u->icl_ua,
			  u->pwr_role == TYPEC_SOURCE ? "source" : "sink",
			  u->data_role == TYPEC_HOST ? "host" : "device",
			  u->dp_svid, u->dp_mode_vdo, u->partner_alt ? "registered" : "-");
}
static DEVICE_ATTR_RO(status);

static struct attribute *usbc_attrs[] = {
	&dev_attr_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(usbc);

/* ---------------------------------------------------------------------------
 * Probe
 */

/*
 * The connector's "altmodes" node, as typec_port_register_altmodes() reads it,
 * but with the error reported: the port altmode takes its own reference to
 * the connector's mode switch, and when its provider (the DP bridge, a
 * module) is probing at the same time the registration fails although the
 * port's lookup passed a moment earlier. Without the port altmode there is
 * no DP, so the probe is retried.
 */
static int usbc_register_port_altmodes(struct max77705_usbc *u)
{
	struct fwnode_handle *altmodes __free(fwnode_handle) =
		fwnode_get_named_child_node(u->connector, "altmodes");
	struct fwnode_handle *child;
	unsigned int n = 0;

	if (!altmodes)
		return 0;
	fwnode_for_each_child_node(altmodes, child) {
		struct typec_altmode_desc desc = { .roles = TYPEC_PORT_DRD };
		struct typec_altmode *alt;

		if (n >= ARRAY_SIZE(u->port_alt))
			break;
		if (fwnode_property_read_u16(child, "svid", &desc.svid) ||
		    fwnode_property_read_u32(child, "vdo", &desc.vdo))
			continue;
		desc.mode = n + 1;
		alt = typec_port_register_altmode(u->port, &desc);
		if (IS_ERR(alt)) {
			fwnode_handle_put(child);
			dev_info(u->dev, "port altmode %04x: %pe%s\n", desc.svid, alt,
				 PTR_ERR(alt) == -EPROBE_DEFER ? "" : ", retrying later");
			return -EPROBE_DEFER;
		}
		typec_altmode_set_ops(alt, &usbc_altmode_ops);
		typec_altmode_set_drvdata(alt, u);
		u->port_alt[n++] = alt;
	}
	return 0;
}

static const struct regmap_config usbc_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = REG_MAX,
};

static const u8 usbc_int_masks[4] = {
	UIC_INT_MASK, CC_INT_MASK, PD_INT_MASK, VDM_INT_MASK,
};

static int max77705_usbc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct i2c_client *pmic = to_i2c_client(dev->parent);
	struct typec_capability cap = { };
	struct max77705_usbc *u;
	struct i2c_client *client;
	unsigned int hw, fw, fw_minor;
	u8 ints[4];
	int ret;

	u = devm_kzalloc(dev, sizeof(*u), GFP_KERNEL);
	if (!u)
		return -ENOMEM;
	u->dev = dev;
	platform_set_drvdata(pdev, u);
	ret = devm_mutex_init(dev, &u->mbox_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &u->alt_lock);
	if (ret)
		return ret;
	spin_lock_init(&u->ev_lock);
	init_completion(&u->mbox_done);
	u->pwr_role = TYPEC_SINK;
	u->data_role = TYPEC_DEVICE;
	u->orientation = TYPEC_ORIENTATION_NONE;

	client = devm_i2c_new_dummy_device(dev, pmic->adapter, MAX77705_USBC_I2C_ADDR);
	if (IS_ERR(client))
		return dev_err_probe(dev, PTR_ERR(client), "USBC I2C device\n");
	u->regmap = devm_regmap_init_i2c(client, &usbc_regmap_config);
	if (IS_ERR(u->regmap))
		return PTR_ERR(u->regmap);

	ret = regmap_read(u->regmap, REG_HW_REV, &hw);
	if (ret)
		return dev_err_probe(dev, ret, "reading HW_REV\n");
	regmap_read(u->regmap, REG_FW_REV, &fw);
	regmap_read(u->regmap, REG_FW_MINOR, &fw_minor);

	u->irq = platform_get_irq(pdev, 0);
	if (u->irq < 0)
		return u->irq;

	u->connector = device_get_named_child_node(dev, "connector");
	if (!u->connector)
		return dev_err_probe(dev, -ENODEV, "no connector node\n");
	/* the connector node has a compatible, but is never a device of its own */
	fw_devlink_purge_absent_suppliers(u->connector);

	u->role_sw = fwnode_usb_role_switch_get(u->connector);
	if (IS_ERR(u->role_sw)) {
		ret = dev_err_probe(dev, PTR_ERR(u->role_sw), "USB role switch\n");
		goto err_fwnode;
	}

	u->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(u->vbus)) {
		if (PTR_ERR(u->vbus) != -ENODEV) {
			ret = dev_err_probe(dev, PTR_ERR(u->vbus), "vbus regulator\n");
			goto err_role;
		}
		u->vbus = NULL;
		dev_warn(dev, "no vbus regulator: not sourcing VBUS\n");
	}

	if (device_property_present(dev, "maxim,charger")) {
		u->charger = devm_power_supply_get_by_reference(dev, "maxim,charger");
		if (IS_ERR(u->charger)) {
			ret = dev_err_probe(dev, PTR_ERR(u->charger), "charger power supply\n");
			goto err_role;
		}
	}

	u->wq = devm_alloc_ordered_workqueue(dev, "%s", 0, dev_name(dev));
	if (!u->wq) {
		ret = -ENOMEM;
		goto err_role;
	}
	INIT_WORK(&u->event_work, usbc_event_work);
	INIT_DELAYED_WORK(&u->probe_work, usbc_probe_work);
	INIT_DELAYED_WORK(&u->discover_work, usbc_discover_work);
	INIT_DELAYED_WORK(&u->poll_work, usbc_poll_work);
	INIT_DELAYED_WORK(&u->enter_retry_work, usbc_enter_retry_work);

	ret = typec_get_fw_cap(&cap, u->connector);
	if (ret) {
		dev_err_probe(dev, ret, "connector capabilities\n");
		goto err_role;
	}
	cap.revision = 0x0130;
	cap.pd_revision = 0x0300;
	cap.svdm_version = SVDM_VER_1_0;
	cap.orientation_aware = 1;
	cap.driver_data = u;
	cap.ops = &usbc_typec_ops;
	u->port = typec_register_port(dev, &cap);
	if (IS_ERR(u->port)) {
		ret = dev_err_probe(dev, PTR_ERR(u->port), "typec port\n");
		goto err_role;
	}
	ret = usbc_register_port_altmodes(u);
	if (ret)
		goto err_port;

	/* masks, then clear what is pending before the handler is in place */
	ret = regmap_bulk_write(u->regmap, REG_UIC_INT_M, usbc_int_masks, sizeof(usbc_int_masks));
	if (ret)
		goto err_port;
	regmap_bulk_read(u->regmap, REG_UIC_INT, ints, sizeof(ints));

	ret = devm_request_threaded_irq(dev, u->irq, NULL, usbc_irq_thread, IRQF_ONESHOT,
					"max77705-usbc", u);
	if (ret) {
		dev_err_probe(dev, ret, "requesting the interrupt\n");
		goto err_port;
	}

	usbc_fix_usb_switch(u);
	regmap_bulk_read(u->regmap, REG_USBC_STATUS1, u->st, ST_LEN);
	usbc_enable_altmode(u);

	dev_info(dev, "MAX77705 USBC: HW rev %#x, firmware %u.%u (product %u), irq %d\n",
		 hw, fw, fw_minor & 0x7, fw_minor >> 3, u->irq);

	/* evaluate whatever is plugged in now */
	scoped_guard(spinlock_irqsave, &u->ev_lock)
		u->poll_discovery = true;
	queue_work(u->wq, &u->event_work);
	if (poll_ms)
		queue_delayed_work(u->wq, &u->poll_work, msecs_to_jiffies(poll_ms));
	return 0;

err_port:
	typec_unregister_altmode(u->port_alt[0]);
	typec_unregister_port(u->port);
err_role:
	usb_role_switch_put(u->role_sw);
err_fwnode:
	fwnode_handle_put(u->connector);
	return ret;
}

static void max77705_usbc_remove(struct platform_device *pdev)
{
	struct max77705_usbc *u = platform_get_drvdata(pdev);

	devm_free_irq(u->dev, u->irq, u);
	cancel_delayed_work_sync(&u->poll_work);
	cancel_delayed_work_sync(&u->enter_retry_work);
	cancel_delayed_work_sync(&u->probe_work);
	cancel_delayed_work_sync(&u->discover_work);
	cancel_work_sync(&u->event_work);
	if (u->attached)
		usbc_detach(u);
	typec_unregister_altmode(u->port_alt[0]);
	typec_unregister_port(u->port);
	usb_role_switch_put(u->role_sw);
	fwnode_handle_put(u->connector);
}

static const struct of_device_id max77705_usbc_of_match[] = {
	{ .compatible = "maxim,max77705-usbc" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77705_usbc_of_match);

static const struct platform_device_id max77705_usbc_id[] = {
	{ "max77705-usbc" },
	{ }
};
MODULE_DEVICE_TABLE(platform, max77705_usbc_id);

static struct platform_driver max77705_usbc_driver = {
	.driver = {
		.name = "max77705-usbc",
		.of_match_table = max77705_usbc_of_match,
		.dev_groups = usbc_groups,
	},
	.probe = max77705_usbc_probe,
	.remove = max77705_usbc_remove,
	.id_table = max77705_usbc_id,
};
module_platform_driver(max77705_usbc_driver);

MODULE_DESCRIPTION("Maxim MAX77705 USB Type-C port controller driver");
MODULE_LICENSE("GPL");
