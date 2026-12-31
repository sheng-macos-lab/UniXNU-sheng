/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Passive HCI H4/ACL/ATT observer, Focus Pen Pro (P81c) gesture decoder,
 * GATT characteristic recorder, and async Write-Without-Response haptic
 * injector for BluetoothProbe.cpp. Freestanding C/C++17, zero heap allocs. */
#ifndef SHENG_PEN_BLE_HCI_H
#define SHENG_PEN_BLE_HCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    SHENG_PEN_BLE_RAW_RING = 4,
    SHENG_PEN_BLE_RAW_BYTES = 24,
    SHENG_PEN_BLE_MAX_CHARS = 24,
    SHENG_PEN_BLE_RX_BUF = 520,
    SHENG_PEN_BLE_TX_BUF = 520,
    SHENG_PEN_BLE_PULSE_NS = 120000000u, /* 120 ms transient state[3] high-bit pulse */
    SHENG_PEN_BLE_BIT_DOUBLE_TAP = (1u << 8),
    SHENG_PEN_BLE_BIT_SLIDE_UP   = (1u << 9),
    SHENG_PEN_BLE_BIT_SLIDE_DOWN = (1u << 10),
};

struct sheng_pen_ble_raw_frame {
    uint64_t ms;
    uint16_t handle;
    uint8_t len;
    uint8_t data[SHENG_PEN_BLE_RAW_BYTES];
};

struct sheng_pen_ble_char_info {
    uint16_t handle;
    uint8_t props;
    uint8_t uuid_len;
    uint16_t uuid16;
};

struct sheng_pen_ble_h4_stream {
    uint8_t buf[SHENG_PEN_BLE_RX_BUF];
    uint16_t len;
    uint16_t expected;
    uint8_t type;
};

struct sheng_pen_ble_state {
    volatile uint32_t lock;
    uint16_t pen_handle;
    uint16_t pressure_handle;
    uint16_t battery_handle;
    uint16_t haptic_handle;
    uint16_t pending_read_by_type_handle;
    uint16_t pending_read_by_type_uuid;
    uint8_t last_kbd_keys[6];
    uint64_t gesture_seq;
    uint64_t squeeze_count;
    uint64_t double_tap_count;
    uint64_t slide_up_count;
    uint64_t slide_down_count;
    uint64_t last_double_tap_ns;
    uint64_t last_slide_up_ns;
    uint64_t last_slide_down_ns;
    uint64_t raw_total;
    struct sheng_pen_ble_raw_frame raw_ring[SHENG_PEN_BLE_RAW_RING];
    uint16_t char_count;
    struct sheng_pen_ble_char_info chars[SHENG_PEN_BLE_MAX_CHARS];
    /* Async haptic queue (single pending slot, 1..3) + second pulse for double-tap. */
    volatile uint32_t haptic_req;
    uint8_t haptic_follow_pulses;
    uint64_t haptic_next_ns;
    uint64_t haptic_tx_count;
    uint32_t injected_pending;
    struct sheng_pen_ble_h4_stream rx;
    struct sheng_pen_ble_h4_stream tx;
};

static inline void sheng_pen_ble_lock(struct sheng_pen_ble_state *st) {
    while (__atomic_exchange_n(&st->lock, 1u, __ATOMIC_ACQUIRE) != 0u) {
        /* spin briefly; critical sections are tiny fixed-size copies */
    }
}

static inline void sheng_pen_ble_unlock(struct sheng_pen_ble_state *st) {
    __atomic_store_n(&st->lock, 0u, __ATOMIC_RELEASE);
}

static inline uint16_t sheng_pen_ble_le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline bool sheng_pen_ble_is_known_mac(const uint8_t peer_le[6]) {
    /* Peer MAC 28:CE:15:17:6E:A8 in LE wire order: A8 6E 17 15 CE 28 */
    static const uint8_t kKnown[6] = {0xa8, 0x6e, 0x17, 0x15, 0xce, 0x28};
    return memcmp(peer_le, kKnown, 6) == 0;
}

static inline void sheng_pen_ble_record_char(struct sheng_pen_ble_state *st,
                                             uint16_t handle, uint8_t props,
                                             uint16_t uuid16, uint8_t uuid_len) {
    if (!handle) return;
    for (uint16_t i = 0; i < st->char_count; ++i) {
        if (st->chars[i].handle == handle) {
            st->chars[i].props = props;
            st->chars[i].uuid16 = uuid16;
            st->chars[i].uuid_len = uuid_len;
            return;
        }
    }
    if (st->char_count < SHENG_PEN_BLE_MAX_CHARS) {
        struct sheng_pen_ble_char_info *c = &st->chars[st->char_count++];
        c->handle = handle;
        c->props = props;
        c->uuid16 = uuid16;
        c->uuid_len = uuid_len;
    }
    if (uuid16 == 0x2a19u) {
        st->battery_handle = handle;
    }
    /* Auto-select writable haptic characteristic: prefer Write-Without-Response (0x04)
     * on non-standard HID control/protocol characteristics (exclude 0x2a4c/0x2a4e/0x2a4d). */
    const bool is_std_hid_ctrl = (uuid_len == 2 &&
        (uuid16 == 0x2a4cu || uuid16 == 0x2a4eu || uuid16 == 0x2a4du || uuid16 == 0x2a00u));
    const bool is_haptic_uuid = (uuid16 == 0x2a06u || uuid16 == 0xfe10u ||
        uuid16 == 0x3802u || (uuid_len == 16 && !is_std_hid_ctrl));
    if ((props & 0x04u) != 0u && !is_std_hid_ctrl) {
        if (!st->haptic_handle || is_haptic_uuid) {
            st->haptic_handle = handle;
        }
    }
}

static inline void sheng_pen_ble_record_raw(struct sheng_pen_ble_state *st,
                                            uint64_t now_ns, uint16_t handle,
                                            const uint8_t *val, size_t val_len) {
    struct sheng_pen_ble_raw_frame *slot = &st->raw_ring[st->raw_total % SHENG_PEN_BLE_RAW_RING];
    slot->ms = now_ns / 1000000ull;
    slot->handle = handle;
    slot->len = (uint8_t)(val_len > SHENG_PEN_BLE_RAW_BYTES ? SHENG_PEN_BLE_RAW_BYTES : val_len);
    if (slot->len) memcpy(slot->data, val, slot->len);
    st->raw_total++;
}

static inline bool sheng_pen_ble_key_was_down(const uint8_t keys[6], uint8_t code) {
    for (unsigned i = 0; i < 6; ++i) {
        if (keys[i] == code) return true;
    }
    return false;
}

static inline void sheng_pen_ble_decode_notification(struct sheng_pen_ble_state *st,
                                                     uint64_t now_ns, uint16_t handle,
                                                     const uint8_t *val, size_t val_len) {
    if (!val || !val_len) return;

    /* 14-byte Focus Pen Pro Report 5 pressure stream: learn handle & skip raw ring spam. */
    if (val_len == 14) {
        st->pressure_handle = handle;
        return;
    }
    /* Skip 1-byte battery level / heartbeat notifications on battery handle. */
    if (val_len == 1 && (handle == st->battery_handle || val[0] <= 100u)) {
        return;
    }

    sheng_pen_ble_record_raw(st, now_ns, handle, val, val_len);

    /* V5.1: 1-byte Focus Pen Pro squeeze notification (observed live: handle=0x002a, len=1, data=0x6e). */
    if (val_len == 1 && val[0] == 0x6eu) {
        st->squeeze_count++;
        st->gesture_seq++;
        return;
    }

    /* Standard 8-byte HID Keyboard report ([mod, res, k0..k5]) from Focus Pen Pro:
     * 0x6e = F19 (P81c squeeze), 0x58 = Keypad Enter (P81c double-tap),
     * 0x4b = Page Up (barrel slide up), 0x4e = Page Down (barrel slide down). */
    if (val_len == 8 && val[1] == 0x00u) {
        bool any = false;
        for (unsigned i = 2; i < 8; ++i) {
            const uint8_t k = val[i];
            if (!k || sheng_pen_ble_key_was_down(st->last_kbd_keys, k)) continue;
            if (k == 0x6eu) {
                st->squeeze_count++;
                st->gesture_seq++;
                any = true;
            } else if (k == 0x58u) {
                st->double_tap_count++;
                st->last_double_tap_ns = now_ns;
                st->gesture_seq++;
                any = true;
            } else if (k == 0x4bu) {
                st->slide_up_count++;
                st->last_slide_up_ns = now_ns;
                st->gesture_seq++;
                any = true;
            } else if (k == 0x4eu) {
                st->slide_down_count++;
                st->last_slide_down_ns = now_ns;
                st->gesture_seq++;
                any = true;
            }
        }
        memcpy(st->last_kbd_keys, val + 2, 6);
        if (any) return;
    }

    /* 4-byte or 5-byte HID Mouse/Wheel report from Focus Pen Pro capacitive barrel slide:
     * [buttons, dx, dy, wheel] (or with Report ID prefix). Non-zero signed wheel triggers slide. */
    if (val_len == 4 || val_len == 5) {
        const int8_t wheel = (int8_t)val[val_len == 4 ? 3 : 4];
        const uint8_t btns = val[val_len == 4 ? 0 : 1];
        const int8_t dx = (int8_t)val[val_len == 4 ? 1 : 2];
        const int8_t dy = (int8_t)val[val_len == 4 ? 2 : 3];
        if (btns == 0u && dx == 0 && dy == 0 && wheel != 0) {
            if (wheel > 0) {
                st->slide_up_count++;
                st->last_slide_up_ns = now_ns;
            } else {
                st->slide_down_count++;
                st->last_slide_down_ns = now_ns;
            }
            st->gesture_seq++;
        }
    }
}

static inline void sheng_pen_ble_handle_rx_frame(struct sheng_pen_ble_state *st,
                                                 uint64_t now_ns, uint8_t type,
                                                 const uint8_t *p, size_t n) {
    if (type == 0x04u && n >= 2) {
        const uint8_t evt = p[0];
        if (evt == 0x3eu && n >= 15) {
            /* LE Meta Event: 0x01 LE Connection Complete, 0x0a LE Enhanced Connection Complete */
            const uint8_t sub = p[2];
            if ((sub == 0x01u || sub == 0x0au) && p[3] == 0x00u) {
                const uint16_t handle = sheng_pen_ble_le16(p + 4) & 0x0fffu;
                const uint8_t *peer = p + 8;
                if (sheng_pen_ble_is_known_mac(peer)) {
                    st->pen_handle = handle;
                    st->injected_pending = 0;
                }
            }
        } else if (evt == 0x05u && n >= 5) {
            /* Disconnection Complete */
            const uint16_t handle = sheng_pen_ble_le16(p + 3) & 0x0fffu;
            if (handle && handle == st->pen_handle) {
                st->pen_handle = 0;
                st->pressure_handle = 0;
                st->haptic_handle = 0;
                st->injected_pending = 0;
                st->haptic_follow_pulses = 0;
                memset(st->last_kbd_keys, 0, sizeof(st->last_kbd_keys));
            }
        }
        return;
    }

    if (type != 0x02u || n < 9) return;
    /* HCI ACL: [handle+flags(2), acl_len(2), l2cap_len(2), cid(2), att...] */
    const uint16_t hdr = sheng_pen_ble_le16(p);
    const uint16_t handle = hdr & 0x0fffu;
    const uint8_t pb = (uint8_t)((hdr >> 12) & 0x3u);
    if (pb == 0x01u) return; /* continuation fragment */
    const uint16_t l2_len = sheng_pen_ble_le16(p + 4);
    const uint16_t cid = sheng_pen_ble_le16(p + 6);
    if (cid != 0x0004u || l2_len < 1u || (size_t)(8u + l2_len) > n) return;
    const uint8_t *att = p + 8;
    const size_t att_len = l2_len;
    const uint8_t op = att[0];

    /* Dynamic pen handle identification: PnP ID (VID=0x0022, PID=0x5081) in Read Response
     * or 14-byte Report 5 notification. */
    if (!st->pen_handle) {
        if (op == 0x1bu && att_len == 3 + 14) {
            st->pen_handle = handle;
            st->pressure_handle = sheng_pen_ble_le16(att + 1);
            return;
        }
        if ((op == 0x0bu || op == 0x09u) && att_len >= 7) {
            for (size_t i = 1; i + 5 <= att_len; ++i) {
                if (att[i] == 0x02u && att[i + 1] == 0x22u && att[i + 2] == 0x00u &&
                    att[i + 3] == 0x81u && att[i + 4] == 0x50u) {
                    st->pen_handle = handle;
                    break;
                }
            }
        }
    }
    if (!st->pen_handle || handle != st->pen_handle) return;

    if (op == 0x09u && att_len >= 2 &&
        st->pending_read_by_type_handle == handle &&
        st->pending_read_by_type_uuid == 0x2803u) {
        /* ATT Read By Type Response for Characteristic Declarations (0x2803). */
        const size_t item_len = att[1];
        if (item_len == 7u || item_len == 21u) {
            for (size_t off = 2; off + item_len <= att_len; off += item_len) {
                const uint8_t props = att[off + 2];
                const uint16_t val_handle = sheng_pen_ble_le16(att + off + 3);
                uint16_t uuid16 = 0;
                uint8_t ulen = (uint8_t)(item_len - 5u);
                if (ulen == 2u) {
                    uuid16 = sheng_pen_ble_le16(att + off + 5);
                } else if (ulen == 16u) {
                    /* Store bytes 12..13 (standard 16-bit alias position in 128-bit UUID) */
                    uuid16 = sheng_pen_ble_le16(att + off + 5 + 12);
                }
                sheng_pen_ble_record_char(st, val_handle, props, uuid16, ulen);
            }
        }
    } else if ((op == 0x1bu || op == 0x1du) && att_len >= 3) {
        const uint16_t val_handle = sheng_pen_ble_le16(att + 1);
        sheng_pen_ble_decode_notification(st, now_ns, val_handle, att + 3, att_len - 3);
    }
}

static inline void sheng_pen_ble_handle_tx_frame(struct sheng_pen_ble_state *st,
                                                 uint8_t type, const uint8_t *p, size_t n) {
    if (type != 0x02u || n < 15) return;
    const uint16_t hdr = sheng_pen_ble_le16(p);
    const uint16_t handle = hdr & 0x0fffu;
    const uint8_t pb = (uint8_t)((hdr >> 12) & 0x3u);
    if (pb == 0x01u) return;
    const uint16_t l2_len = sheng_pen_ble_le16(p + 4);
    const uint16_t cid = sheng_pen_ble_le16(p + 6);
    if (cid != 0x0004u || l2_len < 7u || (size_t)(8u + l2_len) > n) return;
    const uint8_t *att = p + 8;
    if (att[0] == 0x08u && l2_len == 7u) {
        /* ATT Read By Type Request: [op(1), start(2), end(2), uuid16(2)] */
        st->pending_read_by_type_handle = handle;
        st->pending_read_by_type_uuid = sheng_pen_ble_le16(att + 5);
    }
}

static inline size_t sheng_pen_ble_h4_expected(uint8_t type, const uint8_t *hdr, size_t len) {
    if (type == 0x01u) {
        if (len < 3) return 0;
        return 3u + hdr[2];
    }
    if (type == 0x02u) {
        if (len < 4) return 0;
        return 4u + sheng_pen_ble_le16(hdr + 2);
    }
    if (type == 0x03u) {
        if (len < 3) return 0;
        return 3u + hdr[2];
    }
    if (type == 0x04u) {
        if (len < 2) return 0;
        return 2u + hdr[1];
    }
    if (type == 0x05u) {
        if (len < 4) return 0;
        return 4u + (sheng_pen_ble_le16(hdr + 2) & 0x3fffu);
    }
    return 0;
}

static inline void sheng_pen_ble_feed_stream(struct sheng_pen_ble_state *st,
                                             struct sheng_pen_ble_h4_stream *s,
                                             bool is_rx, uint64_t now_ns,
                                             const uint8_t *bytes, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        const uint8_t b = bytes[i];
        if (!s->type) {
            if (b >= 0x01u && b <= 0x05u) {
                s->type = b;
                s->len = 0;
                s->expected = 0;
            }
            continue;
        }
        if (s->len < SHENG_PEN_BLE_RX_BUF) {
            s->buf[s->len] = b;
        }
        s->len++;
        if (!s->expected) {
            const size_t exp = sheng_pen_ble_h4_expected(s->type, s->buf, s->len);
            if (exp) s->expected = (uint16_t)(exp > 0xffffu ? 0xffffu : exp);
        }
        if (s->expected && s->len >= s->expected) {
            if (s->expected <= SHENG_PEN_BLE_RX_BUF) {
                if (is_rx) {
                    sheng_pen_ble_handle_rx_frame(st, now_ns, s->type, s->buf, s->expected);
                } else {
                    sheng_pen_ble_handle_tx_frame(st, s->type, s->buf, s->expected);
                }
            }
            s->type = 0;
            s->len = 0;
            s->expected = 0;
        }
    }
}

static inline void sheng_pen_ble_observe_rx(struct sheng_pen_ble_state *st,
                                            uint64_t now_ns, const uint8_t *bytes, size_t n) {
    if (!st || !bytes || !n) return;
    sheng_pen_ble_lock(st);
    sheng_pen_ble_feed_stream(st, &st->rx, true, now_ns, bytes, n);
    sheng_pen_ble_unlock(st);
}

static inline void sheng_pen_ble_observe_tx(struct sheng_pen_ble_state *st,
                                            const uint8_t *bytes, size_t n) {
    if (!st || !bytes || !n) return;
    sheng_pen_ble_lock(st);
    sheng_pen_ble_feed_stream(st, &st->tx, false, 0, bytes, n);
    sheng_pen_ble_unlock(st);
}

/* Adjust HCI_EVT 0x13 (Number of Completed Packets) when we injected an ACL Write Command
 * directly so bluetoothd's ACL credit accounting stays exact.
 * Returns: 0 = forward original untouched, 1 = forward adjusted (out_len), 2 = suppress completely. */
static inline int sheng_pen_ble_filter_rx_nocp(struct sheng_pen_ble_state *st,
                                               const uint8_t *bytes, size_t n,
                                               uint8_t out_buf[260], size_t *out_len) {
    if (!st || !bytes || n < 8 || bytes[0] != 0x04u || bytes[1] != 0x13u) return 0;
    if ((size_t)(3u + bytes[2]) != n || n > 260u) return 0;
    sheng_pen_ble_lock(st);
    if (!st->injected_pending || !st->pen_handle) {
        sheng_pen_ble_unlock(st);
        return 0;
    }
    const uint8_t nh = bytes[3];
    if ((size_t)(4u + nh * 4u) != n) {
        sheng_pen_ble_unlock(st);
        return 0;
    }
    uint8_t kept = 0;
    bool modified = false;
    out_buf[0] = 0x04u;
    out_buf[1] = 0x13u;
    for (uint8_t i = 0; i < nh; ++i) {
        const size_t off = 4u + (size_t)i * 4u;
        const uint16_t h = sheng_pen_ble_le16(bytes + off);
        uint16_t cnt = sheng_pen_ble_le16(bytes + off + 2);
        if ((h & 0x0fffu) == st->pen_handle && st->injected_pending > 0 && cnt > 0) {
            const uint32_t take = cnt < st->injected_pending ? cnt : st->injected_pending;
            cnt = (uint16_t)(cnt - take);
            st->injected_pending -= take;
            modified = true;
        }
        if (cnt > 0) {
            const size_t doff = 4u + (size_t)kept * 4u;
            out_buf[doff] = (uint8_t)(h & 0xffu);
            out_buf[doff + 1] = (uint8_t)(h >> 8);
            out_buf[doff + 2] = (uint8_t)(cnt & 0xffu);
            out_buf[doff + 3] = (uint8_t)(cnt >> 8);
            kept++;
        }
    }
    sheng_pen_ble_unlock(st);
    if (!modified) return 0;
    if (kept == 0) return 2;
    out_buf[2] = (uint8_t)(1u + kept * 4u);
    out_buf[3] = kept;
    *out_len = 4u + (size_t)kept * 4u;
    return 1;
}

/* Build a pending async ATT Write Command (0x52, Write-Without-Response) for Focus Pen haptic
 * ONLY when TX stream is at a clean H4 packet boundary, pen is connected, and haptic handle is known.
 * Returns packet length (> 0) to transmit via qbt_transmit, or 0 if nothing to send now. */
static inline size_t sheng_pen_ble_build_haptic_tx(struct sheng_pen_ble_state *st,
                                                   uint64_t now_ns,
                                                   uint8_t out_pkt[32]) {
    if (!st || !out_pkt) return 0;
    uint32_t req = __atomic_exchange_n(&st->haptic_req, 0u, __ATOMIC_ACQ_REL);
    sheng_pen_ble_lock(st);
    if (req >= 1u && req <= 3u) {
        if (!st->pen_handle || !st->haptic_handle) {
            /* Pen disconnected or haptic characteristic not yet matched: silently ignore. */
            sheng_pen_ble_unlock(st);
            return 0;
        }
        if (req == 2u) {
            st->haptic_follow_pulses = 1u;
            st->haptic_next_ns = now_ns + 90000000ull; /* 90 ms gap for double-tap */
        } else {
            st->haptic_follow_pulses = 0u;
        }
    } else if (st->haptic_follow_pulses > 0 && now_ns >= st->haptic_next_ns) {
        if (!st->pen_handle || !st->haptic_handle) {
            st->haptic_follow_pulses = 0u;
            sheng_pen_ble_unlock(st);
            return 0;
        }
        req = 1u;
        st->haptic_follow_pulses--;
    } else {
        sheng_pen_ble_unlock(st);
        return 0;
    }

    /* Only inject at clean H4 TX packet boundary. */
    if (st->tx.type != 0u) {
        /* Re-arm for next worker cycle without losing request. */
        __atomic_store_n(&st->haptic_req, req, __ATOMIC_RELEASE);
        sheng_pen_ble_unlock(st);
        return 0;
    }

    /* ATT Write Command (0x52, Write-Without-Response):
     * [H4=0x02, ACL_HDR(2), ACL_LEN(2), L2CAP_LEN(2), CID=0x0004(2), ATT_OP=0x52, HANDLE(2), PAYLOAD(2)] */
    const uint16_t acl_hdr = (uint16_t)(st->pen_handle & 0x0fffu); /* PB=00 first non-flushable */
    const uint16_t att_len = 5u; /* opcode(1) + handle(2) + 2-byte pulse payload */
    const uint16_t acl_len = (uint16_t)(4u + att_len);
    const uint8_t pattern = (req == 3u) ? 0x02u : 0x01u;
    const uint8_t strength = (req == 3u) ? 0x02u : 0x01u;

    out_pkt[0] = 0x02u;
    out_pkt[1] = (uint8_t)(acl_hdr & 0xffu);
    out_pkt[2] = (uint8_t)(acl_hdr >> 8);
    out_pkt[3] = (uint8_t)(acl_len & 0xffu);
    out_pkt[4] = (uint8_t)(acl_len >> 8);
    out_pkt[5] = (uint8_t)(att_len & 0xffu);
    out_pkt[6] = (uint8_t)(att_len >> 8);
    out_pkt[7] = 0x04u;
    out_pkt[8] = 0x00u;
    out_pkt[9] = 0x52u;
    out_pkt[10] = (uint8_t)(st->haptic_handle & 0xffu);
    out_pkt[11] = (uint8_t)(st->haptic_handle >> 8);
    out_pkt[12] = pattern;
    out_pkt[13] = strength;

    st->injected_pending++;
    st->haptic_tx_count++;
    sheng_pen_ble_unlock(st);
    return 14u;
}

static inline void sheng_pen_ble_rollback_haptic_tx(struct sheng_pen_ble_state *st) {
    if (!st) return;
    sheng_pen_ble_lock(st);
    if (st->injected_pending > 0) st->injected_pending--;
    if (st->haptic_tx_count > 0) st->haptic_tx_count--;
    sheng_pen_ble_unlock(st);
}

static inline uint64_t sheng_pen_ble_haptic_deadline(struct sheng_pen_ble_state *st) {
    if (!st) return UINT64_MAX;
    sheng_pen_ble_lock(st);
    const uint64_t d = (st->haptic_follow_pulses > 0 && st->haptic_next_ns) ? st->haptic_next_ns : UINT64_MAX;
    sheng_pen_ble_unlock(st);
    return d;
}

static inline uint64_t sheng_pen_ble_pulse_bits(struct sheng_pen_ble_state *st, uint64_t now_ns) {
    if (!st) return 0;
    sheng_pen_ble_lock(st);
    uint64_t bits = 0;
    if (st->last_double_tap_ns && now_ns >= st->last_double_tap_ns &&
        now_ns - st->last_double_tap_ns < SHENG_PEN_BLE_PULSE_NS) {
        bits |= SHENG_PEN_BLE_BIT_DOUBLE_TAP;
    }
    if (st->last_slide_up_ns && now_ns >= st->last_slide_up_ns &&
        now_ns - st->last_slide_up_ns < SHENG_PEN_BLE_PULSE_NS) {
        bits |= SHENG_PEN_BLE_BIT_SLIDE_UP;
    }
    if (st->last_slide_down_ns && now_ns >= st->last_slide_down_ns &&
        now_ns - st->last_slide_down_ns < SHENG_PEN_BLE_PULSE_NS) {
        bits |= SHENG_PEN_BLE_BIT_SLIDE_DOWN;
    }
    sheng_pen_ble_unlock(st);
    return bits;
}

#ifdef __cplusplus
}
#endif

#endif /* SHENG_PEN_BLE_HCI_H */
