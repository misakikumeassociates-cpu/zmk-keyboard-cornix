/*
 * Cornix dongle status over a second USB HID interface (XIAO dongle = split central).
 *
 * A vendor-defined HID interface (usage page 0xFF00, usage 0x01) with one 64-byte INPUT
 * report, no report ID, no OUTPUT report. The host polls it with GET_REPORT on the control
 * endpoint; nothing is pushed on the interrupt endpoint. Read-only: no PHY control.
 *
 * INPUT report, version 3 (little-endian, 64 bytes):
 *   [0]      version (0x03)
 *   [1]      flags: bit0 = dongle (always 1)
 *   [2]      slot count (2)
 *   [3]      0
 *   [4..7]   dongle uptime in seconds (u32)
 *   [8..31]  slot 0 block
 *   [32..55] slot 1 block
 *   [56..63] 0
 * A slot is the ZMK peripheral slot, i.e. the `source` of peripheral events (0 or 1).
 *
 * Slot block (offset o):
 *   o+0      flags: bit0 connected
 *                   bit1 level valid (connected and a nonzero level has arrived since the
 *                        connection; the level-0 placeholder does not count)
 *                   bit2 side known
 *                   bit3 side is right (only meaningful if bit2)
 *   o+1      level % (0 if not valid)
 *   o+2..5   seconds since this slot's level last arrived (u32, 0xFFFFFFFF never)
 *   o+6..7   connection interval, 1.25 ms units (u16, 0 if not connected)
 *   o+8..9   peripheral latency (u16)
 *   o+10..11 supervision timeout, 10 ms units (u16)
 *   o+12     TX PHY (1M=1, 2M=2, CODED=4, 0 unknown)
 *   o+13     RX PHY
 *   o+14     HCI reason of this slot's last disconnect (0 none)
 *   o+15     0
 *   o+16..17 disconnect count since boot (u16)
 *   o+18..21 seconds since the current connection was established (u32, 0xFFFFFFFF none)
 *   o+22     last key position seen from this slot (0xFF none)
 *   o+23     0
 *
 * Side detection: a peripheral key event carries a position in the 50-key layout; the
 * matrix transform maps it to RC(row, col), and col >= 7 is the right half (cornix-layouts.dtsi).
 *
 * SPDX-License-Identifier: MIT
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zephyr/usb/usb_device.h>

#include <dt-bindings/zmk/matrix_transform.h>

#include <zmk/ble.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/split/central.h>

#define REPORT_SIZE 64
#define STATUS_VERSION 0x03
#define SLOT_COUNT 2
#define SLOT_BASE 8
#define SLOT_SIZE 24
#define RIGHT_COL_MIN 7
#define POS_NONE 0xFF

#define SF_CONNECTED BIT(0)
#define SF_LEVEL_VALID BIT(1)
#define SF_SIDE_KNOWN BIT(2)
#define SF_SIDE_RIGHT BIT(3)

#define HID_GET_REPORT_TYPE_MASK 0xff00
#define HID_GET_REPORT_ID_MASK 0x00ff
#define HID_REPORT_TYPE_INPUT 0x100

BUILD_ASSERT(CONFIG_USB_HID_DEVICE_COUNT >= 2, "needs CONFIG_USB_HID_DEVICE_COUNT=2 (HID_1)");
BUILD_ASSERT(ZMK_SPLIT_BLE_PERIPHERAL_COUNT >= SLOT_COUNT, "needs 2 split peripheral slots");

static const uint8_t report_desc[] = {
    0x06, 0x00, 0xFF,  /* Usage Page (Vendor 0xFF00) */
    0x09, 0x01,        /* Usage (0x01) */
    0xA1, 0x01,        /* Collection (Application) */
    0x15, 0x00,        /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00,  /*   Logical Maximum (255) */
    0x75, 0x08,        /*   Report Size (8) */
    0x95, REPORT_SIZE, /*   Report Count (64) */
    0x09, 0x01,        /*   Usage (0x01) */
    0x81, 0x02,        /*   Input (Data, Var, Abs) */
    0xC0,              /* End Collection */
};

/* ---- Key position -> column, read from the matrix transform in the devicetree ---- */

#define TRANSFORM_NODE DT_NODELABEL(default_transform)
BUILD_ASSERT(DT_NODE_EXISTS(TRANSFORM_NODE), "cornix-layouts.dtsi default_transform not found");

#define MAP_ELEM(node, prop, idx) DT_PROP_BY_IDX(node, prop, idx)
static const uint16_t position_map[] = {
    DT_FOREACH_PROP_ELEM_SEP(TRANSFORM_NODE, map, MAP_ELEM, (,))};

/* ---- Per-slot state ---- */

struct slot_state {
    volatile bool connected;
    volatile bool level_valid;
    volatile bool side_known;
    volatile bool side_right;
    volatile uint8_t last_pos;
    volatile uint8_t last_reason;
    volatile uint16_t disc_count;
    volatile int64_t level_at_ms;   /* -1 = never */
    volatile int64_t conn_at_ms;    /* -1 = none */
    bt_addr_le_t addr;              /* valid while connected */
};

static struct slot_state slots[SLOT_COUNT] = {
    [0] = {.last_pos = POS_NONE, .level_at_ms = -1, .conn_at_ms = -1},
    [1] = {.last_pos = POS_NONE, .level_at_ms = -1, .conn_at_ms = -1},
};

/* ---- ZMK events ---- */

static int battery_listener(const zmk_event_t *eh) {
    const struct zmk_peripheral_battery_state_changed *ev =
        as_zmk_peripheral_battery_state_changed(eh);
    if (ev == NULL || ev->source >= SLOT_COUNT) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    struct slot_state *s = &slots[ev->source];
    /* Disconnect raises a level-0 placeholder; neither it nor events while disconnected are real. */
    if (ev->state_of_charge == 0 || !s->connected) {
        s->level_valid = false;
        return ZMK_EV_EVENT_BUBBLE;
    }

    s->level_at_ms = k_uptime_get();
    s->level_valid = true;
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(cornix_dongle_battery, battery_listener);
ZMK_SUBSCRIPTION(cornix_dongle_battery, zmk_peripheral_battery_state_changed);

static int position_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);
    if (ev == NULL || ev->source >= SLOT_COUNT) { /* also drops SOURCE_LOCAL (255) */
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (ev->position >= ARRAY_SIZE(position_map)) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    struct slot_state *s = &slots[ev->source];
    s->last_pos = (uint8_t)ev->position;
    s->side_right = KT_COL(position_map[ev->position]) >= RIGHT_COL_MIN;
    s->side_known = true;
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(cornix_dongle_pos, position_listener);
ZMK_SUBSCRIPTION(cornix_dongle_pos, zmk_position_state_changed);

/* ---- Connection bookkeeping (central-role LE connections = split peripherals) ---- */

static bool is_split_conn(struct bt_conn *conn, struct bt_conn_info *info) {
    return bt_conn_get_info(conn, info) == 0 && info->type == BT_CONN_TYPE_LE &&
           info->role == BT_CONN_ROLE_CENTRAL;
}

static int slot_for_addr(const bt_addr_le_t *addr) {
    for (int i = 0; i < SLOT_COUNT; i++) {
        if (slots[i].connected && bt_addr_le_cmp(&slots[i].addr, addr) == 0) {
            return i;
        }
    }
    return -1;
}

static void on_connected(struct bt_conn *conn, uint8_t err) {
    struct bt_conn_info info;

    if (err != 0 || !is_split_conn(conn, &info)) {
        return;
    }

    /*
     * ZMK reserved this address (zmk_ble_put_peripheral_addr) before bt_conn_le_create(), so
     * the call only looks the slot up: it matches an existing entry and saves nothing.
     */
    int idx = zmk_ble_put_peripheral_addr(bt_conn_get_dst(conn));
    if (idx < 0 || idx >= SLOT_COUNT) {
        return;
    }

    struct slot_state *s = &slots[idx];
    bt_addr_le_copy(&s->addr, bt_conn_get_dst(conn));
    s->level_valid = false;
    s->conn_at_ms = k_uptime_get();
    s->connected = true;
}

static void on_disconnected(struct bt_conn *conn, uint8_t reason) {
    struct bt_conn_info info;

    if (!is_split_conn(conn, &info)) {
        return;
    }
    int idx = slot_for_addr(bt_conn_get_dst(conn));
    if (idx < 0) {
        return;
    }

    struct slot_state *s = &slots[idx];
    s->connected = false;
    s->level_valid = false;
    s->conn_at_ms = -1;
    s->last_reason = reason;
    s->disc_count++;
}

BT_CONN_CB_DEFINE(cornix_dongle_status_conn_cb) = {
    .connected = on_connected,
    .disconnected = on_disconnected,
};

struct link_info {
    bool found[SLOT_COUNT];
    uint16_t interval[SLOT_COUNT], latency[SLOT_COUNT], timeout[SLOT_COUNT];
    uint8_t tx_phy[SLOT_COUNT], rx_phy[SLOT_COUNT];
};

static void link_cb(struct bt_conn *conn, void *data) {
    struct link_info *li = data;
    struct bt_conn_info info;

    if (!is_split_conn(conn, &info) || info.state != BT_CONN_STATE_CONNECTED) {
        return;
    }
    int idx = slot_for_addr(bt_conn_get_dst(conn));
    if (idx < 0) {
        return;
    }
    li->found[idx] = true;
    li->interval[idx] = info.le.interval;
    li->latency[idx] = info.le.latency;
    li->timeout[idx] = info.le.timeout;
    if (info.le.phy != NULL) {
        li->tx_phy[idx] = info.le.phy->tx_phy;
        li->rx_phy[idx] = info.le.phy->rx_phy;
    }
}

/* ---- USB HID ---- */

static uint8_t report[REPORT_SIZE];

static uint32_t age_s(int64_t at_ms, int64_t now) {
    return (at_ms >= 0 && now >= at_ms) ? (uint32_t)((now - at_ms) / 1000) : 0xFFFFFFFFu;
}

static void build_report(void) {
    int64_t now = k_uptime_get();
    struct link_info li = {0};

    memset(report, 0, sizeof(report));
    report[0] = STATUS_VERSION;
    report[1] = BIT(0);
    report[2] = SLOT_COUNT;
    sys_put_le32((uint32_t)(now / 1000), &report[4]);

    bt_conn_foreach(BT_CONN_TYPE_LE, link_cb, &li);

    for (int i = 0; i < SLOT_COUNT; i++) {
        struct slot_state *s = &slots[i];
        uint8_t *b = &report[SLOT_BASE + i * SLOT_SIZE];
        bool connected = s->connected;
        uint8_t flags = 0;
        uint8_t level = 0;

        if (connected) {
            flags |= SF_CONNECTED;
            if (s->level_valid && zmk_split_central_get_peripheral_battery_level(i, &level) == 0 &&
                level > 0) {
                flags |= SF_LEVEL_VALID;
            } else {
                level = 0;
            }
        }
        if (s->side_known) {
            flags |= SF_SIDE_KNOWN;
            if (s->side_right) {
                flags |= SF_SIDE_RIGHT;
            }
        }

        b[0] = flags;
        b[1] = level;
        sys_put_le32(age_s(s->level_at_ms, now), &b[2]);
        if (connected && li.found[i]) {
            sys_put_le16(li.interval[i], &b[6]);
            sys_put_le16(li.latency[i], &b[8]);
            sys_put_le16(li.timeout[i], &b[10]);
            b[12] = li.tx_phy[i];
            b[13] = li.rx_phy[i];
        }
        b[14] = s->last_reason;
        sys_put_le16(s->disc_count, &b[16]);
        sys_put_le32(connected ? age_s(s->conn_at_ms, now) : 0xFFFFFFFFu, &b[18]);
        b[22] = s->last_pos;
    }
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

static const struct hid_ops dongle_hid_ops = {
    .get_report = get_report_cb,
};

/*
 * Must run before zmk_usb_init() (usb_enable, ZMK_USB_INIT_PRIORITY = 96).
 * ZMK's own HID_0 init uses CONFIG_ZMK_USB_HID_INIT_PRIORITY (95) too.
 */
static int cornix_dongle_status_hid_init(void) {
    const struct device *dev = device_get_binding("HID_1");
    if (dev == NULL) {
        return -ENODEV;
    }

    usb_hid_register_device(dev, report_desc, sizeof(report_desc), &dongle_hid_ops);
    return usb_hid_init(dev);
}

SYS_INIT(cornix_dongle_status_hid_init, APPLICATION, CONFIG_ZMK_USB_HID_INIT_PRIORITY);
