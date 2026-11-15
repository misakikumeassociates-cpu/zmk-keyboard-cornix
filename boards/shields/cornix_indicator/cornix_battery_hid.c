/*
 * Cornix status and PHY control over a second USB HID interface (left half = split central).
 *
 * A vendor-defined HID interface (usage page 0xFF00, usage 0x01) with one 32-byte INPUT
 * report and one 8-byte OUTPUT report, both without report ID. The host polls the INPUT
 * report with GET_REPORT on the control endpoint; nothing is pushed on the interrupt endpoint.
 *
 * INPUT report, version 2 (little-endian):
 *   [0]      version (0x02)
 *   [1]      flags: bit0 = right half connected
 *                   bit1 = right level valid (connected and a level has arrived
 *                          since the connection; the 0 placeholder does not count)
 *   [2]      right level % (0 if not valid)
 *   [3]      left level %
 *   [4..7]   left uptime in seconds (u32)
 *   [8..11]  seconds since the right level was last received (u32, 0xFFFFFFFF if never)
 *   [12..13] connection interval, 1.25 ms units (u16, 0 if no split connection)
 *   [14..15] peripheral latency (u16)
 *   [16..17] supervision timeout, 10 ms units (u16)
 *   [18]     current TX PHY of the split connection (1M=1, 2M=2, CODED=4; 0 unknown/none)
 *   [19]     current RX PHY
 *   [20]     requested PHY mode (0=1M, 1=Coded S2, 2=Coded S8)
 *   [21]     HCI reason of the last split disconnect (0 if none)
 *   [22..23] number of split disconnects since boot (u16)
 *   [24..27] seconds since the current split connection was established
 *            (u32, 0xFFFFFFFF if none)
 *   [28]     last PHY-update result (int8: 0 ok, negative errno from the API call,
 *            0x7F if none yet)
 *   [29..31] 0
 *
 * OUTPUT report (8 bytes):
 *   [0] = 0x01 "set PHY mode", [1] = mode (0=1M, 1=Coded S2, 2=Coded S8). Anything else is
 *   ignored. The mode is not persisted: after a reboot it is 1M again and no PHY update is
 *   requested at boot.
 *
 * SPDX-License-Identifier: MIT
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zephyr/usb/usb_device.h>

#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/split/central.h>
#include <zmk/split/transport/central.h>

#define REPORT_SIZE 32
#define OUT_REPORT_SIZE 8
#define STATUS_VERSION 0x02
#define FLAG_PEER_CONNECTED BIT(0)
#define FLAG_PEER_LEVEL_VALID BIT(1)

#define CMD_SET_PHY_MODE 0x01
#define PHY_MODE_1M 0
#define PHY_MODE_CODED_S2 1
#define PHY_MODE_CODED_S8 2
#define PHY_RESULT_NONE 0x7F
#define REAPPLY_DELAY_MS 2000

#define HID_GET_REPORT_TYPE_MASK 0xff00
#define HID_GET_REPORT_ID_MASK 0x00ff
#define HID_REPORT_TYPE_INPUT 0x100
#define HID_REPORT_TYPE_OUTPUT 0x200

/* Same trick as cornix_indicator.c: the active split transport tells us if the right is connected. */
extern const struct zmk_split_transport_central *active_transport;

static const uint8_t report_desc[] = {
    0x06, 0x00, 0xFF,       /* Usage Page (Vendor 0xFF00) */
    0x09, 0x01,             /* Usage (0x01) */
    0xA1, 0x01,             /* Collection (Application) */
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00,       /*   Logical Maximum (255) */
    0x75, 0x08,             /*   Report Size (8) */
    0x95, REPORT_SIZE,      /*   Report Count (32) */
    0x09, 0x01,             /*   Usage (0x01) */
    0x81, 0x02,             /*   Input (Data, Var, Abs) */
    0x95, OUT_REPORT_SIZE,  /*   Report Count (8) */
    0x09, 0x01,             /*   Usage (0x01) */
    0x91, 0x02,             /*   Output (Data, Var, Abs) */
    0xC0,                   /* End Collection */
};

/* Uptime (ms) when the right level last arrived; -1 = never. 0 placeholders do not count. */
static volatile int64_t right_level_at_ms = -1;
static volatile bool right_level_valid;

static bool peer_connected(void) {
    if (active_transport == NULL || active_transport->api == NULL ||
        active_transport->api->get_status == NULL) {
        return false;
    }
    struct zmk_split_transport_status status = active_transport->api->get_status();
    return status.connections != ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_DISCONNECTED;
}

static int battery_listener(const zmk_event_t *eh) {
    const struct zmk_peripheral_battery_state_changed *ev =
        as_zmk_peripheral_battery_state_changed(eh);
    if (ev == NULL || ev->source != 0) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    /* Disconnect raises a level-0 placeholder; neither it nor events while disconnected are real. */
    if (ev->state_of_charge == 0 || !peer_connected()) {
        right_level_valid = false;
        return ZMK_EV_EVENT_BUBBLE;
    }

    right_level_at_ms = k_uptime_get();
    right_level_valid = true;
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(cornix_battery_hid, battery_listener);
ZMK_SUBSCRIPTION(cornix_battery_hid, zmk_peripheral_battery_state_changed);

/* ---- Split link (central role) bookkeeping and PHY control ---- */

static volatile uint8_t phy_mode = PHY_MODE_1M; /* requested mode; never persisted */
static volatile int8_t phy_result = PHY_RESULT_NONE;
static volatile uint8_t last_disc_reason;
static volatile uint16_t disc_count;
static volatile int64_t conn_at_ms = -1;

struct link_ctx {
    bool found;
    bool apply; /* issue a PHY update on the found connection */
    int apply_err;
    uint16_t interval, latency, timeout;
    uint8_t tx_phy, rx_phy;
};

/* The split link is the connection where we are the central; host links are peripheral role. */
static bool is_split_conn(struct bt_conn *conn, struct bt_conn_info *info) {
    return bt_conn_get_info(conn, info) == 0 && info->type == BT_CONN_TYPE_LE &&
           info->role == BT_CONN_ROLE_CENTRAL;
}

static int request_phy(struct bt_conn *conn, uint8_t mode) {
    if (mode == PHY_MODE_1M) {
        return bt_conn_le_phy_update(conn, BT_CONN_LE_PHY_PARAM_1M);
    }
    const struct bt_conn_le_phy_param param = {
        .options = (mode == PHY_MODE_CODED_S2) ? BT_CONN_LE_PHY_OPT_CODED_S2
                                               : BT_CONN_LE_PHY_OPT_CODED_S8,
        .pref_tx_phy = BT_GAP_LE_PHY_CODED,
        .pref_rx_phy = BT_GAP_LE_PHY_CODED,
    };
    return bt_conn_le_phy_update(conn, &param);
}

static void link_cb(struct bt_conn *conn, void *data) {
    struct link_ctx *ctx = data;
    struct bt_conn_info info;

    if (ctx->found || !is_split_conn(conn, &info) || info.state != BT_CONN_STATE_CONNECTED) {
        return;
    }
    ctx->found = true;
    ctx->interval = info.le.interval;
    ctx->latency = info.le.latency;
    ctx->timeout = info.le.timeout;
    if (info.le.phy != NULL) {
        ctx->tx_phy = info.le.phy->tx_phy;
        ctx->rx_phy = info.le.phy->rx_phy;
    }
    if (ctx->apply) {
        ctx->apply_err = request_phy(conn, phy_mode);
    }
}

static void apply_phy_work_fn(struct k_work *work) {
    struct link_ctx ctx = {.apply = true};

    bt_conn_foreach(BT_CONN_TYPE_LE, link_cb, &ctx);
    int err = ctx.found ? ctx.apply_err : -ENOTCONN;
    phy_result = (err < -128) ? -128 : (int8_t)err;
}

static K_WORK_DEFINE(apply_phy_work, apply_phy_work_fn);

static void reapply_work_fn(struct k_work *work) {
    if (phy_mode != PHY_MODE_1M) {
        k_work_submit(&apply_phy_work);
    }
}

static K_WORK_DELAYABLE_DEFINE(reapply_work, reapply_work_fn);

static void on_connected(struct bt_conn *conn, uint8_t err) {
    struct bt_conn_info info;

    if (err != 0 || !is_split_conn(conn, &info)) {
        return;
    }
    conn_at_ms = k_uptime_get();
    /* Give GATT discovery a head start before moving the PHY. */
    if (phy_mode != PHY_MODE_1M) {
        k_work_reschedule(&reapply_work, K_MSEC(REAPPLY_DELAY_MS));
    }
}

static void on_disconnected(struct bt_conn *conn, uint8_t reason) {
    struct bt_conn_info info;

    if (!is_split_conn(conn, &info)) {
        return;
    }
    conn_at_ms = -1;
    last_disc_reason = reason;
    disc_count++;
    k_work_cancel_delayable(&reapply_work);
}

static void on_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *param) {
    struct bt_conn_info info;

    /* The callback carries no HCI status; the new PHYs are read back via bt_conn_get_info(). */
    if (is_split_conn(conn, &info)) {
        phy_result = 0;
    }
}

BT_CONN_CB_DEFINE(cornix_battery_hid_conn_cb) = {
    .connected = on_connected,
    .disconnected = on_disconnected,
    .le_phy_updated = on_phy_updated,
};

/* ---- USB HID ---- */

static uint8_t report[REPORT_SIZE];

static void build_report(void) {
    uint8_t flags = 0;
    uint8_t right = 0;
    int64_t now = k_uptime_get();
    int64_t at = right_level_at_ms;
    bool connected = peer_connected();

    if (connected) {
        flags |= FLAG_PEER_CONNECTED;
        if (right_level_valid) {
            uint8_t level = 0;
            if (zmk_split_central_get_peripheral_battery_level(0, &level) == 0 && level > 0) {
                flags |= FLAG_PEER_LEVEL_VALID;
                right = level;
            }
        }
    } else {
        right_level_valid = false;
    }

    uint32_t age = 0xFFFFFFFFu;
    if (at >= 0 && now >= at) {
        age = (uint32_t)((now - at) / 1000);
    }

    memset(report, 0, sizeof(report));
    report[0] = STATUS_VERSION;
    report[1] = flags;
    report[2] = right;
    report[3] = zmk_battery_state_of_charge();
    sys_put_le32((uint32_t)(now / 1000), &report[4]);
    sys_put_le32(age, &report[8]);

    struct link_ctx ctx = {0};
    bt_conn_foreach(BT_CONN_TYPE_LE, link_cb, &ctx);
    if (ctx.found) {
        sys_put_le16(ctx.interval, &report[12]);
        sys_put_le16(ctx.latency, &report[14]);
        sys_put_le16(ctx.timeout, &report[16]);
        report[18] = ctx.tx_phy;
        report[19] = ctx.rx_phy;
    }
    report[20] = phy_mode;
    report[21] = last_disc_reason;
    sys_put_le16(disc_count, &report[22]);
    int64_t cat = conn_at_ms;
    uint32_t conn_age = 0xFFFFFFFFu;
    if (ctx.found && cat >= 0 && now >= cat) {
        conn_age = (uint32_t)((now - cat) / 1000);
    }
    sys_put_le32(conn_age, &report[24]);
    report[28] = (uint8_t)phy_result;
}

static int get_report_cb(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                         uint8_t **data) {
    if ((setup->wValue & HID_GET_REPORT_TYPE_MASK) != HID_REPORT_TYPE_INPUT ||
        (setup->wValue & HID_GET_REPORT_ID_MASK) != 0) {
        return -ENOTSUP;
    }

    build_report();
    *data = report;
    *len = REPORT_SIZE;
    return 0;
}

static int set_report_cb(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                         uint8_t **data) {
    if ((setup->wValue & HID_GET_REPORT_TYPE_MASK) != HID_REPORT_TYPE_OUTPUT ||
        (setup->wValue & HID_GET_REPORT_ID_MASK) != 0) {
        return -ENOTSUP;
    }

    /* No blocking BT calls here: store the mode and let the system workqueue apply it. */
    if (*len >= 2 && (*data)[0] == CMD_SET_PHY_MODE && (*data)[1] <= PHY_MODE_CODED_S8) {
        phy_mode = (*data)[1];
        k_work_submit(&apply_phy_work);
    }
    return 0;
}

static const struct hid_ops battery_hid_ops = {
    .get_report = get_report_cb,
    .set_report = set_report_cb,
};

/*
 * Must run before zmk_usb_init() (usb_enable, ZMK_USB_INIT_PRIORITY = 96).
 * ZMK's own HID_0 init uses CONFIG_ZMK_USB_HID_INIT_PRIORITY (95) too.
 */
static int cornix_battery_hid_init(void) {
    const struct device *dev = device_get_binding("HID_1");
    if (dev == NULL) {
        return -ENODEV;
    }

    usb_hid_register_device(dev, report_desc, sizeof(report_desc), &battery_hid_ops);
    return usb_hid_init(dev);
}

SYS_INIT(cornix_battery_hid_init, APPLICATION, CONFIG_ZMK_USB_HID_INIT_PRIORITY);
