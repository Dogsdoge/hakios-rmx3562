/*
 * The touch screen of the realme GT Neo3 (RMX3562): a Synaptics S3910 on SPI2 of the MT6895, as a
 * source of touches for /dev/redwood-touch (sys/redwood_input.h). Only with boot-arg
 * touchscreen=4: every address below belongs to this phone.
 *
 * Unlike the Infinix's TD4160 (redwood_tcm.c), whose firmware the loader pushes in before the
 * kernel starts, the S3910 boots from its own flash already in application mode: nothing is
 * downloaded here. The chip is reset, asked what it is, told which report to send, and from then on
 * it is read. The conversation is TouchComm generation 1 (SynaTcm.c/.h, next to this file); this
 * file is the bus it runs on and the thread that keeps it going.
 *
 * There is no clock, pin or SPI framework in this kernel, so the driver reaches the registers
 * itself:
 *   pins     GPIO110 is the chip select, 111 the data out, 112 the clock and 109 the data in, all at
 *            function 1; GPIO135 is the interrupt line, low while the chip has something to say;
 *            GPIO212 its reset, active low. The MT6895 keeps DIR/DOUT/DIN one register per
 *            THIRTY-TWO pins and the four-bit function per eight; the MT6768 layout this driver
 *            was adapted from had all its pins in the first thirty-two and could use one register.
 *   SPI      the controller in FIFO mode, polled, with commands and reports also driven by hand:
 *            at bring-up every byte goes through the four pins, twenty microseconds a byte, the
 *            way the loader reads this family of chips. The FIFO path stays for when the
 *            controller's clock is known.
 *   chip     a message is a 0xa5 marker, a code, two bytes of length, the payload and a 0x5a; the
 *            touch report inside is a bit stream the chip itself describes when asked, so the
 *            payload is parsed by SynaTcm.c, not by a layout written here
 * No interrupt is used: a thread looks at the interrupt line (boot-arg touch_poll_us=N: every N
 * microseconds instead of 8000), the same way the TD4160's driver beside this one does. The line
 * only gates the reads -- nothing is read while it is high, because reading a chip that has nothing
 * to say puts its side of the bus out of step.
 *
 * Register layouts: Linux drivers/spi/spi-mt65xx.c, drivers/pinctrl/mediatek/pinctrl-mt6895.c, and
 * for the chip's own language linux-sm8450-mainline's synaptics_tcm_spi.c as SynaTcm.c documents it.
 *
 * Everything that still has to be measured on the phone is marked TODO(BRINGUP); facts settled
 * from read-only live-DT / debugfs / sysfs data are marked VERIFIED with their source.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/hakios.pmif.h>
#include <sys/systm.h>

/*
 * THIS49: the framebuffer driver re-sends the panel's init once frames are going
 * (MiniIOMobileFramebuffer.cpp), which is the display reference Android has and
 * this port did not: Android initialises the panel on live touch supplies and only
 * then resets the chip. The reset below waits for that replay; the flag tells the
 * framebuffer driver the supplies are up before it sends anything.
 */
volatile uint32_t hakios_s3910_rails_on;                /* read by MiniIOMobileFramebuffer.cpp */

// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synaptics TouchComm (generation 1) host protocol for the S3910 ("syna,s3910") as linux-sm8450-mainline 568f678 runs it on
// sm8475-realme-senna-b (drivers/input/touchscreen/synaptics_tcm_spi.c). Written from the protocol that driver documents; no code
// is copied (that driver is GPL-2.0). No hardware access here: the caller supplies the SPI transfers, a sleep and a clock.
//
//   command  one SPI write {opcode, length LE16, payload}
//   message  one SPI read of at most 64 bytes (the controller's read chunk), clocking out 0xff: {0xa5, code, length LE16, payload,
//            0x5a}. A longer message continues in reads of at most 64 bytes that start {0xa5, 0x03} and carry the next bytes of
//            payload and padding. Codes 0x00 idle, 0x02 busy and 0x03 continued read carry nothing; 0x01 ok and 0x0f error answer
//            a command; 0x10 and up are reports (0x10 identify, 0x11 touch).
//   touch report  a bit stream described by the touch report configuration: a byte code of {field, bit width} pairs with a
//            repeated per-object block, read with GET_TOUCH_REPORT_CONFIG.
#ifndef SYNA_TCM_H
#define SYNA_TCM_H
#include <stdint.h>
#include <stddef.h>

#define SYNA_RD_CHUNK 256u   // Android's MTK driver reads 256 bytes; app info allows a 256-byte report
#define SYNA_MAX_PAYLOAD 4096u
#define SYNA_MAX_CONFIG 128u
#define SYNA_MAX_OBJECTS 16u

#define SYNA_CMD_IDENTIFY 0x02
#define SYNA_CMD_ENABLE_REPORT 0x05
#define SYNA_CMD_DISABLE_REPORT 0x06
#define SYNA_CMD_GET_APP_INFO 0x20
#define SYNA_CMD_GET_TOUCH_REPORT_CONFIG 0x25
#define SYNA_CMD_SET_TOUCH_REPORT_CONFIG 0x26
#define SYNA_CMD_SET_DYNAMIC_CONFIG 0x24
#define SYNA_CMD_GET_DYNAMIC_CONFIG 0x23
#define SYNA_CMD_GET_BOOT_INFO 0x10
#define SYNA_CMD_RUN_APPLICATION_FIRMWARE 0x14
#define SYNA_CMD_EXIT_DEEP_SLEEP 0x2d
#define SYNA_CMD_PRODUCTION_TEST 0x2a
#define SYNA_DC_IN_WAKEUP_GESTURE_MODE 0x09
#define SYNA_DC_SET_REPORT_FRE 0xe6
#define SYNA_DC_NO_DOZE 0x01
#define SYNA_DC_DISABLE_HSYNC 0x05
#define SYNA_DC_CONTROL_LBP_HBP 0x11
#define SYNA_DC_STIMULUS_FINGERS 0x0a
#define SYNA_DC_TOUCH_HOLD 0xd4
#define SYNA_DC_GRIP_ENABLED 0xde
#define SYNA_DC_CHARGER_CONNECTED 0x07
#define SYNA_DC_DARK_ZONE_ENABLE 0xdd
#define SYNA_DC_GRIP_DARK_ZONE_X 0xdf
#define SYNA_DC_GRIP_DARK_ZONE_Y 0xe0
#define SYNA_DC_GRIP_ABS_DARK_X 0xe1
#define SYNA_DC_GRIP_ABS_DARK_Y 0xe2
#define SYNA_DC_GRIP_ABS_DARK_SEL 0xe5
#define SYNA_DC_GRIP_ROATE_TO_HORIZONTAL_LEVEL 0xdc
#define SYNA_DC_ERROR_PRIORITY 0xd5
#define SYNA_DC_NOISE_LENGTH 0xd6
#define SYNA_DC_LOW_TEMP_ENABLE 0xfd
#define SYNA_DC_REZERO_ON_EXIT_DEEP_SLEEP 0x06
#define SYNA_DC_GRIP_SUPPRESSION_ENABLED 0x0b
#define SYNA_DC_FREQUENCE_HOPPING 0xd2
#define SYNA_DC_GESTURE_MASK 0xfe
#define SYNA_TEST_RAW_CAP 0x16
#define SYNA_TEST_FULLRAW_CAP 0x05
#define SYNA_TEST_DELTA_NOISE 0x0a
#define SYNA_TEST_HYBRIDRAW_CAP 0x12
#define SYNA_REPORT_DELTA 0x12
#define SYNA_REPORT_RAW 0x13
#define SYNA_REPORT_LOG 0x9f
#define SYNA_STATUS_IDLE 0x00
#define SYNA_STATUS_OK 0x01
#define SYNA_STATUS_BUSY 0x02
#define SYNA_STATUS_CONTINUED 0x03
#define SYNA_REPORT_IDENTIFY 0x10
#define SYNA_REPORT_TOUCH 0x11
#define SYNA_REPORT_HBP_TOUCH 0x23
#define SYNA_MODE_APPLICATION 0x01

// Errors (negative), as the GENI library numbers them where they overlap.
#define SYNA_ERR_BUS (-5)
#define SYNA_ERR_PROTO (-71)
#define SYNA_ERR_SIZE (-90)
#define SYNA_ERR_TIMEOUT (-110)
#define SYNA_ERR_STATUS (-121)
#define SYNA_ERR_MODE (-19)
#define SYNA_ERR_CONFIG (-22)

struct syna_bus {
    void *ctx;
    int (*write)(void *ctx, const uint8_t *tx, size_t len);   // 0 on success
    int (*read)(void *ctx, uint8_t *rx, size_t len);          // clocks out 0xff; 0 on success
    void (*sleep_ms)(void *ctx, unsigned ms);
    uint64_t (*now_ms)(void *ctx);
};

struct syna_object {uint32_t status, x, y, z, wx, wy;};

struct syna_tcm {
    struct syna_bus bus;
    uint8_t rx[SYNA_RD_CHUNK];
    uint8_t cmd[SYNA_MAX_CONFIG + 3];
    uint8_t payload[SYNA_MAX_PAYLOAD];
    unsigned payload_len;
    uint8_t code;
    // Identify report
    uint8_t version, mode;
    char part[17];
    // Application info
    unsigned max_x, max_y, max_objects;
    unsigned app_status;
    // Dynamic config readback
    unsigned dc_gesture, dc_freq, dc_doze;
    unsigned dc_hold, dc_grip, dc_fingers;
    unsigned dc_hsync, dc_lbp;
    unsigned dc_error, dc_noise, dc_charger, dc_lowtemp;
    // Touch report configuration
    uint8_t config[SYNA_MAX_CONFIG];
    unsigned config_len;
    int config_replaced;          // the firmware's configuration had no coordinates; the default one was installed
    struct syna_object objects[SYNA_MAX_OBJECTS];
    // Evidence
    uint32_t messages, reports, bad_marker, bad_padding, bad_continued, too_long;
    uint32_t rpt_touch, rpt_hbp, rpt_log, rpt_other;
    // THIS42: the raw image (0x13) window's fingerprint: frames, hash, changes, length, unsigned
    // min/max and the count of nonzero nodes.
    uint32_t r_frames, r_changes, r_len, r_hash, r_nz, r_min, r_max;
    uint8_t last_header[4];
    // THIS32: the 0x9f report is Synaptics' struct health_info (ten LE16 fields, 20 bytes).
    unsigned h_valid, h_grip_count, h_grip_x, h_grip_y, h_scans, h_base_err;
    unsigned h_freq, h_noise, h_cid, h_shield, h_rst;
};

// One message into t->code / t->payload. 0, or a negative error (SYNA_ERR_PROTO: not a message, e.g. the controller is not talking).
int syna_recv(struct syna_tcm *t);
// Write a command and collect its response; reports meanwhile are dropped (an identify report answers IDENTIFY). Polls every
// 15 ms for at most 500 ms.
int syna_command(struct syna_tcm *t, uint8_t opcode, const uint8_t *payload, unsigned len);
// After reset: IDENTIFY (application mode required), GET_APP_INFO (size, objects). Returns once the
// chip is in application mode; syna_config() is the vendor's report configuration.
int syna_setup(struct syna_tcm *t);

// Unpack the touch report in t->payload into t->objects (status 0 = lifted). 0, or SYNA_ERR_CONFIG for an object index out of range.
int syna_parse_touch(struct syna_tcm *t);
#endif

// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synaptics TouchComm generation 1 host protocol (SynaTcm.h). Behaviour follows linux-sm8450-mainline's synaptics_tcm_spi.c as
// documented there; the implementation is this file's own.

#define MARKER 0xa5
#define PADDING 0x5a
#define HEADER 4u
#define RESPONSE_MS 1000u
#define RESPONSE_TEST_MS 6000u
#define POLL_MS 15u

// Touch report configuration op codes (each but the structural ones is followed by its bit width).
enum {
    OP_END = 0, OP_FOREACH_ACTIVE = 1, OP_FOREACH = 2, OP_FOREACH_END = 3, OP_PAD = 4,
    OP_INDEX = 6, OP_CLASS = 7, OP_X = 8, OP_Y = 9, OP_Z = 10, OP_WX = 11, OP_WY = 12, OP_ACTIVE_COUNT = 24,
};

// The configuration installed when the firmware's carries no coordinates (as mainline does): per active object index 4, class 4,
// x 16, y 16, z 8, x width 12, y width 12 bits.
static const uint8_t kDefaultConfig[] = {
    OP_FOREACH_ACTIVE, OP_INDEX, 4, OP_CLASS, 4, OP_X, 16, OP_Y, 16, OP_Z, 8, OP_WX, 12, OP_WY, 12, OP_FOREACH_END, OP_END,
};

// The vendor's normal-mode report layout (syna_set_normal_report_config): gesture fields first, then one active object's
// index, class, 16-bit x and y, 12-bit widths and 32-bit grip info. The chip's stored default is not this layout, and
// without the normal layout the firmware does not report touches (THIS24: identify/app-info/enable all succeeded, 0 reports).
static const uint8_t kNormalConfig[SYNA_MAX_CONFIG] = {
    0x10, 8,                // TOUCH_GESTURE_DOUBLE_TAP, 8 bits
    0xc6, 48,               // TOUCH_REPORT_GESTURE_INFO, 48 bits
    OP_FOREACH_ACTIVE,
    OP_INDEX, 4,            // index
    OP_CLASS, 4,            // classification
    OP_X, 16,               // x
    OP_Y, 16,               // y
    OP_WX, 12,              // x width
    OP_WY, 12,              // y width
    0xcb, 32,               // TOUCH_REPORT_CUSTOMER_GRIP_INFO, 32 bits
    OP_FOREACH_END, OP_END,
    // The rest is the chip's maximum config size, zero after END, as the vendor sends it.
};

static unsigned le16(const uint8_t *p) {return (unsigned)p[0] | (unsigned)p[1] << 8;}
static unsigned min_u(unsigned a, unsigned b) {return a < b ? a : b;}

static void s3910_log(const char *format, ...);

/*
 * THIS32: REPORT_LOG (0x9f) is not text. It carries Synaptics' struct health_info -- ten LE16
 * fields, the same 20 bytes the vendor's syna_tcm_get_health_info() reads: grip/frequency
 * counters, baseline errors, the current scan frequency, noise, and a shield / reset reason.
 * Decoding it says whether the chip is scanning at all and whether it is suppressing touches.
 */
static void
s3910_health(struct syna_tcm *t)
{
    if (t->payload_len < 20) return;
    t->h_valid = 1;
    t->h_grip_count = le16(t->payload + 0);
    t->h_grip_x = le16(t->payload + 2);
    t->h_grip_y = le16(t->payload + 4);
    t->h_scans = le16(t->payload + 6);
    t->h_base_err = le16(t->payload + 8);
    t->h_freq = le16(t->payload + 10);
    t->h_noise = le16(t->payload + 12);
    t->h_cid = le16(t->payload + 14);
    t->h_shield = le16(t->payload + 16);
    t->h_rst = le16(t->payload + 18);
    s3910_log("s3910: health grip=%u (%u,%u) scans=%u base_err=%#x freq=%u noise=%u "
        "cid=%u shield=%#x rst=%#x\n",
        t->h_grip_count, t->h_grip_x, t->h_grip_y, t->h_scans, t->h_base_err,
        t->h_freq, t->h_noise, t->h_cid, t->h_shield, t->h_rst);
}

int syna_recv(struct syna_tcm *t)
{
    uint8_t *rx = t->rx;
    if (t->bus.read(t->bus.ctx, rx, SYNA_RD_CHUNK)) return SYNA_ERR_BUS;
    memcpy(t->last_header, rx, HEADER);
    if (rx[0] != MARKER) {++t->bad_marker; return SYNA_ERR_PROTO;}
    t->code = rx[1];
    t->payload_len = 0;
    /* THIS29: which report codes are actually on the wire; the chip may be in HBP (0x23), not LBP (0x11). */
    if (t->code >= SYNA_REPORT_IDENTIFY) {
        if (t->code == SYNA_REPORT_TOUCH) ++t->rpt_touch;
        else if (t->code == SYNA_REPORT_HBP_TOUCH) ++t->rpt_hbp;
        else if (t->code == SYNA_REPORT_LOG) ++t->rpt_log;
        else ++t->rpt_other;
    }
    const unsigned len = le16(rx + 2);
    // Idle, busy and continued-read headers carry nothing, whatever their length field says.
    if (t->code == SYNA_STATUS_IDLE || t->code == SYNA_STATUS_BUSY || t->code == SYNA_STATUS_CONTINUED) return 0;
    if (len > SYNA_MAX_PAYLOAD) {++t->too_long; return SYNA_ERR_SIZE;}
    const unsigned total = HEADER + len + 1;   // header, payload, padding
    unsigned have = min_u(len, SYNA_RD_CHUNK - HEADER);
    memcpy(t->payload, rx + HEADER, have);
    if (total <= SYNA_RD_CHUNK) {
        if (rx[total - 1] != PADDING) {++t->bad_padding; return SYNA_ERR_PROTO;}
    } else {
        // The rest of the stream (payload, then the padding byte) in reads that each start {0xa5, 0x03}.
        unsigned rest = total - SYNA_RD_CHUNK;
        while (rest) {
            const unsigned chunk = min_u(rest, SYNA_RD_CHUNK - 2);
            if (t->bus.read(t->bus.ctx, rx, chunk + 2)) return SYNA_ERR_BUS;
            if (rx[0] != MARKER || rx[1] != SYNA_STATUS_CONTINUED) {++t->bad_continued; return SYNA_ERR_PROTO;}
            const unsigned take = min_u(chunk, len - have);
            memcpy(t->payload + have, rx + 2, take);
            have += take;
            rest -= chunk;
            if (!rest && rx[2 + chunk - 1] != PADDING) {++t->bad_padding; return SYNA_ERR_PROTO;}
        }
    }
    t->payload_len = len;
    ++t->messages;
    if (t->code == SYNA_REPORT_RAW) {
        uint32_t hash = 2166136261u, nonzero = 0, lo = 65535, hi = 0;

        for (unsigned i = 0; i + 1 < len; i += 2) {
            const uint8_t b0 = t->payload[i], b1 = t->payload[i + 1];
            const uint32_t value = (uint32_t)b0 | ((uint32_t)b1 << 8);

            hash = (hash ^ b0) * 16777619u;
            hash = (hash ^ b1) * 16777619u;
            if (value) ++nonzero;
            if (value < lo) lo = value;
            if (value > hi) hi = value;
        }
        if (len & 1) hash = (hash ^ t->payload[len - 1]) * 16777619u;
        ++t->r_frames;
        if (t->r_frames == 1) {
            s3910_log("s3910: raw head %02x %02x %02x %02x %02x %02x %02x %02x len=%u\n",
                t->payload[0], t->payload[1], t->payload[2], t->payload[3],
                t->payload[4], t->payload[5], t->payload[6], t->payload[7], len);
        }
        if (t->r_frames > 1 && hash != t->r_hash) ++t->r_changes;
        t->r_hash = hash;
        t->r_len = len;
        t->r_min = lo;
        t->r_max = hi;
        t->r_nz = nonzero;
    }
    if (t->code == SYNA_REPORT_LOG) s3910_health(t);
    return 0;
}

int syna_command(struct syna_tcm *t, uint8_t opcode, const uint8_t *payload, unsigned len)
{
    if (len + 3 > sizeof t->cmd) return SYNA_ERR_SIZE;
    t->cmd[0] = opcode;
    t->cmd[1] = (uint8_t)len;
    t->cmd[2] = (uint8_t)(len >> 8);
    if (len) memcpy(t->cmd + 3, payload, len);
    if (t->bus.write(t->bus.ctx, t->cmd, len + 3)) return SYNA_ERR_BUS;
    const uint64_t deadline = t->bus.now_ms(t->bus.ctx) +
        (opcode == SYNA_CMD_PRODUCTION_TEST ? RESPONSE_TEST_MS : RESPONSE_MS);
    do {
        t->bus.sleep_ms(t->bus.ctx, POLL_MS);
        const int r = syna_recv(t);
        if (r == SYNA_ERR_PROTO) continue;          // the controller is not talking yet
        if (r) return r;
        if (t->code == SYNA_REPORT_IDENTIFY &&
            (opcode == SYNA_CMD_IDENTIFY || opcode == SYNA_CMD_GET_BOOT_INFO)) return 0;
        if (opcode == SYNA_CMD_PRODUCTION_TEST && t->code >= SYNA_REPORT_IDENTIFY) return 0;
        if (t->code >= SYNA_REPORT_IDENTIFY) continue;   // a report, not the response
        if (t->code == SYNA_STATUS_OK) return 0;
        if (t->code == SYNA_STATUS_IDLE || t->code == SYNA_STATUS_BUSY) continue;
        return SYNA_ERR_STATUS;
    } while (t->bus.now_ms(t->bus.ctx) < deadline);
    return SYNA_ERR_TIMEOUT;
}

static int
syna_get_dynamic(struct syna_tcm *t, uint8_t id, unsigned *value)
{
    const uint8_t request = id;

    if (syna_command(t, SYNA_CMD_GET_DYNAMIC_CONFIG, &request, 1)) return -1;
    if (t->payload_len < 2) return -1;
    *value = le16(t->payload);
    return 0;
}

static void
syna_dc(struct syna_tcm *t, uint8_t id, unsigned value)
{
    uint8_t p[3] = {id, (uint8_t)value, (uint8_t)(value >> 8)};

    (void)syna_command(t, SYNA_CMD_SET_DYNAMIC_CONFIG, p, sizeof p);
}

static int config_has_coordinates(const uint8_t *c, unsigned n)
{
    int x = 0, y = 0;
    for (unsigned i = 0; i < n; ++i) {
        const uint8_t op = c[i];
        if (op == OP_END) break;
        if (op == OP_FOREACH_ACTIVE || op == OP_FOREACH || op == OP_FOREACH_END || op == OP_PAD) continue;
        if (op == OP_X) x = 1;
        if (op == OP_Y) y = 1;
        ++i;   // its bit width
    }
    return x && y;
}

static int read_config(struct syna_tcm *t)
{
    const int r = syna_command(t, SYNA_CMD_GET_TOUCH_REPORT_CONFIG, NULL, 0);
    if (r) return r;
    if (!t->payload_len || t->payload_len > sizeof t->config) return SYNA_ERR_PROTO;
    t->config_len = t->payload_len;
    memcpy(t->config, t->payload, t->config_len);
    return 0;
}

int syna_setup(struct syna_tcm *t)
{
    int r;

    // The OPLUS vendor's syna_tcm_reset(): identify first. The S3910 boots from its own flash in
    // application mode, so only a chip that answers in bootloader mode gets
    // RUN_APPLICATION_FIRMWARE (0x14). THIS35 sent GET_BOOT_INFO then 0x14 unconditionally on a
    // chip that was already in application mode; 0x14 restarts the application, and the restarted
    // application does not start the AFE scan (the digital core still answers every command).
    r = syna_command(t, SYNA_CMD_IDENTIFY, NULL, 0);
    if (r) return r;
    if (t->payload_len < 18) return SYNA_ERR_PROTO;
    t->version = t->payload[0];
    t->mode = t->payload[1];
    memcpy(t->part, t->payload + 2, 16);
    t->part[16] = 0;
    s3910_log("s3910: identify mode=%u part=%s\n", t->mode, t->part);
    if (t->mode != SYNA_MODE_APPLICATION) {
        s3910_log("s3910: mode %u: running the application firmware\n", t->mode);
        (void)syna_command(t, SYNA_CMD_RUN_APPLICATION_FIRMWARE, NULL, 0);
        t->bus.sleep_ms(t->bus.ctx, 100);
        r = syna_command(t, SYNA_CMD_IDENTIFY, NULL, 0);
        if (r) return r;
        if (t->payload_len < 18) return SYNA_ERR_PROTO;
        t->version = t->payload[0];
        t->mode = t->payload[1];
        memcpy(t->part, t->payload + 2, 16);
        t->part[16] = 0;
        s3910_log("s3910: identify2 mode=%u part=%s\n", t->mode, t->part);
        if (t->mode != SYNA_MODE_APPLICATION) return SYNA_ERR_MODE;
    }
    if ((r = read_config(t))) return r;
    if ((r = syna_command(t, SYNA_CMD_GET_APP_INFO, NULL, 0))) return r;
    // Application info: eight LE16 fields, a 16-byte customer config id, then max x, max y, max objects (offsets 32, 34, 36).
    if (t->payload_len < 46) return SYNA_ERR_PROTO;
    t->max_x = le16(t->payload + 32);
    t->max_y = le16(t->payload + 34);
    t->max_objects = le16(t->payload + 36);
    t->app_status = le16(t->payload + 2);
    if (!t->max_objects) t->max_objects = 10;
    if (t->max_objects > SYNA_MAX_OBJECTS) t->max_objects = SYNA_MAX_OBJECTS;
    if (!t->max_x || !t->max_y) return SYNA_ERR_CONFIG;
    s3910_log("s3910: app info ver=%u status=%u cfg=%u payload=%u rows=%u cols=%u hybrid=%u buttons=%u\n",
        le16(t->payload + 0), le16(t->payload + 2), le16(t->payload + 12),
        le16(t->payload + 14), le16(t->payload + 40), le16(t->payload + 42),
        le16(t->payload + 44), le16(t->payload + 38));

    // THIS42: the scan is sampled here, before any of the vendor configuration, so the log says
    // whether the chip was already not scanning when it reached application mode or whether one
    // of the writes below stops it. syna_config() is the rest of the vendor setup.
    return 0;
}

int syna_config(struct syna_tcm *t)
{
    int r;

    // THIS34: the vendor probe's order (operate_mode_switch): fingerprint hold, edge/grip and dark
    // zone, charger, smooth/sensitive; then the normal report config, gesture, 60 Hz and the log
    // report. The extra hsync/no-doze/LBP writes are gone: Android never makes them, and the chip's
    // own defaults are what its working boot runs with.
    syna_dc(t, SYNA_DC_TOUCH_HOLD, 0);
    syna_dc(t, SYNA_DC_GRIP_ENABLED, 1);
    syna_dc(t, SYNA_DC_DARK_ZONE_ENABLE, 5);
    syna_dc(t, SYNA_DC_GRIP_DARK_ZONE_X, 0x24);
    syna_dc(t, SYNA_DC_GRIP_DARK_ZONE_Y, 0xf5);
    syna_dc(t, SYNA_DC_GRIP_ABS_DARK_X, 10);
    syna_dc(t, SYNA_DC_GRIP_ABS_DARK_Y, 10);
    syna_dc(t, SYNA_DC_GRIP_ABS_DARK_SEL, 0);
    syna_dc(t, SYNA_DC_GRIP_ROATE_TO_HORIZONTAL_LEVEL, 0);
    syna_dc(t, SYNA_DC_CHARGER_CONNECTED, 0);
    syna_dc(t, SYNA_DC_ERROR_PRIORITY, 64);
    syna_dc(t, SYNA_DC_NOISE_LENGTH, 40);
    syna_dc(t, SYNA_DC_LOW_TEMP_ENABLE, 0);
    syna_dc(t, SYNA_DC_REZERO_ON_EXIT_DEEP_SLEEP, 1);
    syna_dc(t, SYNA_DC_GRIP_SUPPRESSION_ENABLED, 1);
    syna_dc(t, SYNA_DC_FREQUENCE_HOPPING, 255);
    syna_dc(t, SYNA_DC_GESTURE_MASK, 0xffff);

    if (syna_command(t, SYNA_CMD_SET_TOUCH_REPORT_CONFIG, kNormalConfig, sizeof kNormalConfig)) {
        t->config_replaced = 1;
        if ((r = syna_command(t, SYNA_CMD_SET_TOUCH_REPORT_CONFIG, kDefaultConfig, sizeof kDefaultConfig))) return r;
    }
    if ((r = read_config(t))) return r;
    if (!config_has_coordinates(t->config, t->config_len)) return SYNA_ERR_CONFIG;
    (void)syna_command(t, SYNA_CMD_GET_APP_INFO, NULL, 0);

    syna_dc(t, SYNA_DC_IN_WAKEUP_GESTURE_MODE, 0);
    syna_dc(t, SYNA_DC_SET_REPORT_FRE, 0);       // the vendor's 60 Hz maps to 0, not 1

    const uint8_t report = SYNA_REPORT_LOG;
    r = syna_command(t, SYNA_CMD_ENABLE_REPORT, &report, 1);
    (void)syna_get_dynamic(t, SYNA_DC_IN_WAKEUP_GESTURE_MODE, &t->dc_gesture);
    (void)syna_get_dynamic(t, SYNA_DC_SET_REPORT_FRE, &t->dc_freq);
    (void)syna_get_dynamic(t, SYNA_DC_NO_DOZE, &t->dc_doze);
    (void)syna_get_dynamic(t, SYNA_DC_TOUCH_HOLD, &t->dc_hold);
    (void)syna_get_dynamic(t, SYNA_DC_GRIP_ENABLED, &t->dc_grip);
    (void)syna_get_dynamic(t, SYNA_DC_STIMULUS_FINGERS, &t->dc_fingers);
    (void)syna_get_dynamic(t, SYNA_DC_DISABLE_HSYNC, &t->dc_hsync);
    (void)syna_get_dynamic(t, SYNA_DC_CONTROL_LBP_HBP, &t->dc_lbp);
    (void)syna_get_dynamic(t, SYNA_DC_ERROR_PRIORITY, &t->dc_error);
    (void)syna_get_dynamic(t, SYNA_DC_NOISE_LENGTH, &t->dc_noise);
    (void)syna_get_dynamic(t, SYNA_DC_CHARGER_CONNECTED, &t->dc_charger);
    (void)syna_get_dynamic(t, SYNA_DC_LOW_TEMP_ENABLE, &t->dc_lowtemp);
    return r;
}

// Bits [offset, offset + bits) of the payload, least significant first, bytes in order.
static uint32_t field(const uint8_t *p, unsigned bytes, unsigned offset, unsigned bits)
{
    if (!bits || bits > 32 || offset + bits > bytes * 8) return 0;
    uint32_t v = 0;
    for (unsigned i = 0; i < bits; ++i) v |= (uint32_t)((p[(offset + i) >> 3] >> ((offset + i) & 7)) & 1) << i;
    return v;
}

int syna_parse_touch(struct syna_tcm *t)
{
    const uint8_t *c = t->config;
    const unsigned n = t->config_len, payloadBits = t->payload_len * 8;
    unsigned i = 0, offset = 0, loop = 0, loopBits = 0, object = 0, seen = 0, active = 0;
    int activeOnly = 0, haveActive = 0, haveIndex = 0;
    memset(t->objects, 0, sizeof t->objects);
    while (i < n) {
        const uint8_t op = c[i++];
        if (op == OP_END) break;
        if (op == OP_FOREACH_ACTIVE || op == OP_FOREACH) {
            activeOnly = op == OP_FOREACH_ACTIVE;
            loop = i;
            object = seen = 0;
            haveIndex = 0;
            loopBits = 0;
            unsigned j = i;
            for (; j < n && c[j] != OP_FOREACH_END && c[j] != OP_END; ++j)
                if (c[j] != OP_PAD && j + 1 < n) loopBits += c[++j];
            // An active-object block with no count and no room for one object is skipped.
            if (activeOnly && !haveActive && offset + loopBits > payloadBits) i = (j < n && c[j] == OP_FOREACH_END) ? j + 1 : j;
            continue;
        }
        if (op == OP_FOREACH_END) {
            ++seen;
            if (!activeOnly) {
                if (++object < t->max_objects) i = loop;
            } else if (haveActive ? seen < active : (seen < t->max_objects && offset + loopBits <= payloadBits)) {
                if (!haveIndex) object = seen;   // no index field: the objects come in order
                i = loop;
            }
            continue;
        }
        if (op == OP_PAD) {offset = (offset + 7) & ~7u; continue;}
        if (i >= n || offset >= payloadBits) break;
        const unsigned bits = c[i++];
        const uint32_t v = field(t->payload, t->payload_len, offset, bits);
        offset += bits;
        switch (op) {
        case OP_INDEX:
            if (v >= t->max_objects || v >= SYNA_MAX_OBJECTS) return SYNA_ERR_CONFIG;
            object = v;
            haveIndex = 1;
            break;
        case OP_ACTIVE_COUNT:
            active = min_u(v, t->max_objects);
            haveActive = 1;
            if (!active) return 0;
            break;
        case OP_CLASS: t->objects[object].status = v; break;
        case OP_X: t->objects[object].x = v; break;
        case OP_Y: t->objects[object].y = v; break;
        case OP_Z: t->objects[object].z = v; break;
        case OP_WX: t->objects[object].wx = v; break;
        case OP_WY: t->objects[object].wy = v; break;
        default: break;   // timestamp, gestures, grip: not used
        }
    }
    ++t->reports;
    return 0;
}



extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

/*
 * VERIFIED from live DT: vdd_2v8-supply requests 3.0 V (0x2dc6c0 uV) despite the property name,
 * vcc_1v8-supply requests 1.8 V (0x1b7740 uV), both through PMIC VTP/VMC regulators
 * (min 1.2 V / max 3.5 V).  The old "2.8 V" assumption was wrong.
 * VERIFIED from running Android (read-only): /sys/class/regulator shows mt6368_vtp and mt6368_vmc
 * both state=enabled / num_users=1, so the rails are left on by the platform at runtime.
 *
 * TODO(BRINGUP) -- MUST MEASURE: whether the UEFI/LK handoff leaves those rails and the SPI2 clock
 * gate ON under XNU is unmeasured; there is no PMIC or clock-gate code here. Before syna_setup()
 * on the first bring-up, read back the VTP/VMC enable state and the SPI2 clock gate. If IDENTIFY
 * gets no answer at all, check those two first and the pinmux second.
 */
#define SPI2_PHYS       0x11012000
#define SPI2_SIZE       0x1000
#define GPIO_PHYS       0x10005000
#define GPIO_SIZE       0x1000

static vm_offset_t spi, gpio;

extern void loader_log_line(const char *line);

/*
 * One line into both logs: printf reaches the kernel message buffer (and, through the loader,
 * the tail of it that survives the 128 KiB ring), while loader_log_line writes the same text
 * into the loader's own log, which keeps whole lines however far the message buffer has wrapped.
 */
static void
s3910_log(const char *format, ...)
{
	char line[256];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	loader_log_line(line);
	printf("%s", line);
}

/*
 * The panel's two supplies, from the vendor touch driver's touchpanel_common_driver.c:
 * vdd_2v8 is mt6368_vtp at 3.0 V and vcc_1v8 is mt6368_vmc at 1.8 V. Android's regulator
 * framework enables both at probe; this kernel has none, and whether the boot chain leaves
 * them on is unmeasured. Read the PMIC's own enable and selector bytes, then turn them on at
 * the vendor's voltages only when they are not already on.
 *
 * Register addresses and table indexes: drivers/regulator/mt6368-regulator.c. VTP and VMC
 * share ldo_volt_table1, where selector 4 is 1.8 V and selector 11 is 3.0 V.
 */
#define MT6368_SID      PMIF_SID_MT6368
#define VTP_EN_REG      0x1c87u
#define VTP_VOSEL_REG   0x1da5u
#define VMC_EN_REG      0x1ca4u
#define VMC_VOSEL_REG   0x1dadu
#define VTP_3000MV      11u
#define VMC_1800MV      4u

static bool
rail_read(uint16_t reg, uint8_t *value)
{
	pmif_status_t status = pmif_read8(MT6368_SID, reg, value);

	if (status != PMIF_OK) {
		s3910_log("s3910: pmic read %#04x: %s\n", reg, pmif_status_name(status));
		return false;
	}
	return true;
}

static bool
rail_write(uint16_t reg, uint8_t value)
{
	pmif_status_t status = pmif_write8(MT6368_SID, reg, value);

	if (status != PMIF_OK) {
		s3910_log("s3910: pmic write %#04x=%#02x: %s\n", reg, value, pmif_status_name(status));
		return false;
	}
	return true;
}

static void
s3910_rails_on(void)
{
	uint8_t vtp_en = 0, vtp_sel = 0, vmc_en = 0, vmc_sel = 0;
	bool vtp_ok, vmc_ok;

	if (pmif_init() != PMIF_OK) {
		s3910_log("s3910: the PMIC bus did not map; the rails stay as they are\n");
		return;
	}
	vtp_ok = rail_read(VTP_EN_REG, &vtp_en) && rail_read(VTP_VOSEL_REG, &vtp_sel);
	vmc_ok = rail_read(VMC_EN_REG, &vmc_en) && rail_read(VMC_VOSEL_REG, &vmc_sel);
	s3910_log("s3910: rails before: vtp%s en=%u sel=%u; vmc%s en=%u sel=%u\n",
	    vtp_ok ? "" : "?", vtp_en, vtp_sel, vmc_ok ? "" : "?", vmc_en, vmc_sel);

	/* avdd first, then vddi, the order the vendor's power_control() uses. */
	if (vtp_ok) {
		if ((vtp_sel & 0xf) != VTP_3000MV) {
			rail_write(VTP_VOSEL_REG, (uint8_t)((vtp_sel & ~0xf) | VTP_3000MV));
		}
		if (!(vtp_en & 0x1)) {
			rail_write(VTP_EN_REG, (uint8_t)(vtp_en | 0x1));
		}
	}
	if (vmc_ok) {
		if ((vmc_sel & 0xf) != VMC_1800MV) {
			rail_write(VMC_VOSEL_REG, (uint8_t)((vmc_sel & ~0xf) | VMC_1800MV));
		}
		if (!(vmc_en & 0x1)) {
			rail_write(VMC_EN_REG, (uint8_t)(vmc_en | 0x1));
		}
	}
	s3910_log("s3910: rails settle 200 ms before reset (Pagani/Ace-6 timing)\n");
	delay(200000);

	if (rail_read(VTP_EN_REG, &vtp_en) && rail_read(VTP_VOSEL_REG, &vtp_sel) &&
	    rail_read(VMC_EN_REG, &vmc_en) && rail_read(VMC_VOSEL_REG, &vmc_sel)) {
		s3910_log("s3910: rails after: vtp en=%u sel=%u; vmc en=%u sel=%u\n",
		    vtp_en, vtp_sel, vmc_en, vmc_sel);
	}
	/*
	 * THIS48: the stock Android PMIC state (read from
	 * /sys/kernel/debug/regmap/0-05/registers) has more than EN/LP/VOSEL:
	 * VTP 0x1c88=0x31 and VMC 0x1ca5=0x11 are the LDO ILIM/current-limit
	 * registers, plus the per-LDO config block around them.  The XNU driver
	 * only wrote 0x1c87/0x1da5/0x1ca4/0x1dad, so the AFE may be
	 * current-starved while the digital core still answers.  Match the whole
	 * Android VTP/VMC block and clear the ELR5 enable-sequence-off bit.
	 */
	{
		static const struct { uint16_t reg; uint8_t value; } android_ldo[] = {
			{0x1c80, 0x00}, {0x1c81, 0xe1}, {0x1c82, 0x00}, {0x1c83, 0x10},
			{0x1c84, 0x02}, {0x1c85, 0x00}, {0x1c86, 0x00}, {0x1c87, 0x01},
			{0x1c88, 0x31}, {0x1c89, 0x00}, {0x1c8a, 0x30}, {0x1c8b, 0x03},
			{0x1c8c, 0x00}, {0x1c8d, 0x00}, {0x1c8e, 0x80}, {0x1c8f, 0x00},
			{0x1ca0, 0x00}, {0x1ca1, 0x00}, {0x1ca2, 0x00}, {0x1ca3, 0x04},
			{0x1ca4, 0x01}, {0x1ca5, 0x11}, {0x1ca6, 0x00}, {0x1ca7, 0x30},
			{0x1ca8, 0x03}, {0x1ca9, 0x00}, {0x1caa, 0x00}, {0x1cab, 0x80},
			{0x1cac, 0x00}, {0x1cad, 0x00}, {0x1cae, 0x00}, {0x1caf, 0x00},
			{0x1da0, 0x00}, {0x1da1, 0x0d}, {0x1da2, 0x4b}, {0x1da3, 0x04},
			{0x1da4, 0x00}, {0x1da5, 0x0b}, {0x1da6, 0x4b}, {0x1da7, 0x04},
			{0x1da8, 0x00}, {0x1da9, 0x0b}, {0x1daa, 0x23}, {0x1dab, 0x1a},
			{0x1dac, 0x00}, {0x1dad, 0x04}, {0x1dae, 0x4b}, {0x1daf, 0x06},
			{0x1db0, 0x00}, {0x1db1, 0x0d},
		};
		uint8_t value = 0;

		for (unsigned i = 0; i < sizeof android_ldo / sizeof android_ldo[0]; i++) {
			if (!rail_read(android_ldo[i].reg, &value)) continue;
			if (value == android_ldo[i].value) continue;
			s3910_log("s3910: pmic %#04x=%#02x -> %#02x (Android)\n",
			    android_ldo[i].reg, value, android_ldo[i].value);
			rail_write(android_ldo[i].reg, android_ldo[i].value);
		}
		if (rail_read(0x014b, &value) && (value & 0x1)) {
			s3910_log("s3910: ELR5 %#02x -> 0 (enable sequence on)\n", value);
			rail_write(0x014b, (uint8_t)(value & ~0x1u));
		}
	}
}

/*
 * TODO(BRINGUP) -- MUST MEASURE: the SPI mode is the one thing that cannot be settled from the
 * read-only material. VERIFIED from live DT: the phone's spi2 node sets neither spi-cpol nor
 * spi-cpha, which is mode 0 by Linux's default; but the TD4160 beside this driver runs the same
 * controller in mode 3, and the 0xff the protocol clocks out says nothing about the mode (that is
 * a data value, not a clock phase). Test: boot the default mode 0; if IDENTIFY (0x02) gets no
 * answer, or messages arrive with a bad 0xa5 marker, rebuild with -DS3910_SPI_MODE=3 and retry.
 * Nothing else changes.
 */
#ifndef S3910_SPI_MODE
#define S3910_SPI_MODE   0
#endif
#if S3910_SPI_MODE == 0
#define S3910_CLOCK_IDLE_HIGH   0
#elif S3910_SPI_MODE == 3
#define S3910_CLOCK_IDLE_HIGH   1
#else
#error "S3910_SPI_MODE must be 0 or 3"
#endif

static inline uint32_t
rd(vm_offset_t base, uint32_t at)
{
	return *(volatile uint32_t *)(base + at);
}

static inline void
wr(vm_offset_t base, uint32_t at, uint32_t value)
{
	*(volatile uint32_t *)(base + at) = value;
}

/* ---- the pins ---- */

/*
 * The MT6895 keeps a direction, an output and an input register per THIRTY-TWO pins, sixteen
 * bytes apart: pins 0..31 at 0x004/0x104/0x200, 32..63 at 0x014/0x114/0x210, and so on
 * (Linux pinctrl-mtk-common: din_offset + (pin / 32) * 16). Only the four-bit function field is
 * per eight pins, at 0x300 + (pin / 8) * 0x10.
 *
 * The MT6768 driver this was adapted from had its four pins in the first thirty-two, so it could
 * use one fixed register; this phone's pins are 109, 110, 111, 112, 135 and 212, and a pin / 8
 * stride aimed the reset, the chip select and the clock at registers that belong to no pin of
 * this block. That is why nothing was ever clocked out.
 */
#define GPIO_DIR_SET(group)     (0x004 + 0x10 * (group))
#define GPIO_DIR_CLR(group)     (0x008 + 0x10 * (group))
#define GPIO_DOUT_SET(group)    (0x104 + 0x10 * (group))
#define GPIO_DOUT_CLR(group)    (0x108 + 0x10 * (group))
#define GPIO_DIN(group)         (0x200 + 0x10 * (group))
#define GPIO_MODE(pin)          (0x300 + ((pin) / 8) * 0x10)
#define GPIO_MODE_SHIFT(pin)    (((pin) % 8) * 4)
#define GPIO_DRV(pin)           (0x500 + ((pin) / 8) * 0x10)
#define GPIO_DRV_SHIFT(pin)     (((pin) % 8) * 4)
#define GPIO_PUPD(pin)          (0x600 + ((pin) / 8) * 0x10)
#define GPIO_PUPD_SHIFT(pin)    (((pin) % 8) * 2)
#define GPIO_GROUP(pin)         ((pin) / 32)
#define GPIO_BIT(pin)           (1u << ((pin) % 32))

#define PIN_MI          109             /* the chip's data out, the controller's in */
#define PIN_CS          110
#define PIN_MO          111
#define PIN_CLK         112
#define PIN_IRQ         135             /* low while a report waits */
#define PIN_RST         212             /* reset, active low */
#define PIN_PANEL_RST   41              /* panel reset, live DT panel2 (Tianma) reset-gpios */
#define PIN_IRIS_RST    193             /* IRIS pw-reset, live DT panel2 irisreset-gpios */

#define PIN_FUNC_SPI    1
#define PIN_FUNC_GPIO   0

/*
 * The four SPI pins as a list, not as an interval: on this SoC the data-in pin has the lowest number
 * and the clock the highest, so the "for pin = CS to MI" of the MT6768 driver would walk the wrong
 * pins (and stop before the clock).
 */
static const unsigned spi_pins[] = { PIN_MI, PIN_CS, PIN_MO, PIN_CLK };

static inline void
pin_dir(unsigned pin, bool out)
{
	wr(gpio, out ? GPIO_DIR_SET(GPIO_GROUP(pin)) : GPIO_DIR_CLR(GPIO_GROUP(pin)),
	    GPIO_BIT(pin));
}

static inline void
pin_set(unsigned pin, bool high)
{
	wr(gpio, high ? GPIO_DOUT_SET(GPIO_GROUP(pin)) : GPIO_DOUT_CLR(GPIO_GROUP(pin)),
	    GPIO_BIT(pin));
}

static inline bool
pin_get(unsigned pin)
{
	return (rd(gpio, GPIO_DIN(GPIO_GROUP(pin))) & GPIO_BIT(pin)) != 0;
}

/* Long enough for a pad to settle; one register read is already most of a microsecond. */
static inline void
pin_settle(void)
{
	(void)rd(gpio, GPIO_DIN(GPIO_GROUP(PIN_MI)));
	(void)rd(gpio, GPIO_DIN(GPIO_GROUP(PIN_MI)));
}

static void
pin_mode(unsigned pin, uint32_t function)
{
	uint32_t at = GPIO_MODE(pin);
	uint32_t shift = GPIO_MODE_SHIFT(pin);

	wr(gpio, at, (rd(gpio, at) & ~(0xfu << shift)) | (function << shift));
}

static void
pins_to_spi(void)
{
	for (unsigned i = 0; i < sizeof spi_pins / sizeof spi_pins[0]; i++) {
		const unsigned pin = spi_pins[i];
		uint32_t at, value;

		pin_mode(pin, PIN_FUNC_SPI);
		at = GPIO_DRV(pin);
		value = rd(gpio, at);
		wr(gpio, at, (value & ~(0xfu << GPIO_DRV_SHIFT(pin))) |
		    (6u << GPIO_DRV_SHIFT(pin)));
		at = GPIO_PUPD(pin);
		value = rd(gpio, at);
		wr(gpio, at, value & ~(0x3u << GPIO_PUPD_SHIFT(pin)));
	}
	__asm__ volatile ("dsb sy");
}

static void
pins_to_spi_controller(void)
{
	for (unsigned i = 0; i < sizeof spi_pins / sizeof spi_pins[0]; i++) {
		const unsigned pin = spi_pins[i];
		uint32_t at, value;

		if (pin == PIN_CS) {
			continue;
		}
		pin_mode(pin, PIN_FUNC_SPI);
		at = GPIO_DRV(pin);
		value = rd(gpio, at);
		wr(gpio, at, (value & ~(0xfu << GPIO_DRV_SHIFT(pin))) |
		    (6u << GPIO_DRV_SHIFT(pin)));
		at = GPIO_PUPD(pin);
		value = rd(gpio, at);
		wr(gpio, at, value & ~(0x3u << GPIO_PUPD_SHIFT(pin)));
	}
	pin_mode(PIN_CS, PIN_FUNC_GPIO);
	pin_set(PIN_CS, true);
	pin_dir(PIN_CS, true);
	__asm__ volatile ("dsb sy");
}

static void
pins_to_gpio(void)
{
	for (unsigned i = 0; i < sizeof spi_pins / sizeof spi_pins[0]; i++) {
		pin_mode(spi_pins[i], PIN_FUNC_GPIO);
	}
	pin_dir(PIN_CS, true);
	pin_dir(PIN_MO, true);
	pin_dir(PIN_CLK, true);
	pin_dir(PIN_MI, false);
	pin_set(PIN_CS, true);
	pin_set(PIN_CLK, S3910_CLOCK_IDLE_HIGH ? true : false);
	__asm__ volatile ("dsb sy");
}

/*
 * The interrupt line and the reset are plain GPIOs: the line is read, the reset is driven. The line
 * is only ever read as a level from here, so it stays at function 0 -- the EINT block it may
 * normally belong to is not touched.
 *
 * VERIFIED from /proc/interrupts ("mtk-eint 135 Level touch-00") and live DT: irq-gpio =
 * <&pio 135 0x2008>, flags 0x2008 = LEVEL_LOW | IRQF_ONESHOT. A level-low line read as a GPIO
 * matches that; no EINT setup is needed for the polling gate.
 */
static void
pins_init(void)
{
	uint32_t at, value;

	pin_mode(PIN_IRQ, PIN_FUNC_GPIO);
	pin_dir(PIN_IRQ, false);
	at = GPIO_PUPD(PIN_IRQ);
	value = rd(gpio, at);
	wr(gpio, at, value & ~(0x3u << GPIO_PUPD_SHIFT(PIN_IRQ)));
	pin_mode(PIN_RST, PIN_FUNC_GPIO);
	pin_dir(PIN_RST, true);
	__asm__ volatile ("dsb sy");
}

/*
 * Reset, active low: held for a millisecond, then let go. The loader does not bring this chip up for
 * us (there is no touch code in the UEFI firmware), so the kernel does it here before the first
 * command.
 *
 * VERIFIED from live DT: reset-gpio = <&pio 212 0x01>; flags 0x01 = GPIO_ACTIVE_LOW (Linux
 * ACTIVE_HIGH=0 / ACTIVE_LOW=1). Driving the line low to reset and high to release is correct.
 *
 * TODO(BRINGUP) -- MUST MEASURE: the release-to-first-command wait (20 ms) is a guess; the time
 * Android's driver allows is not in the material. If IDENTIFY times out on a cold boot but works
 * when the chip was already warm, raise this wait (and the 1 ms reset hold) and retry.
 */
static void
s3910_reset(void)
{
	/*
	 * The vendor driver's numbers (synaptics_tcm_S3910.h): reset held low for 10 ms after the
	 * rails are up, then 80 ms before the first command. This driver used 1 ms and 20 ms,
	 * which is shorter than the chip's own bring-up sequence.
	 */
	pin_set(PIN_RST, false);
	delay(10000);
	pin_set(PIN_RST, true);
	delay(80000);
}

/* ---- the SPI controller ---- */

#define SPI_CFG0        0x00
#define SPI_CFG1        0x04
#define SPI_TX_DATA     0x10
#define SPI_RX_DATA     0x14
#define SPI_CMD         0x18
#define SPI_STATUS0     0x1c
#define SPI_PAD_SEL     0x24
#define SPI_CFG2        0x28

#define SPI_CMD_ACT     (1u << 0)
#define SPI_CMD_RST     (1u << 2)
#define SPI_CMD_CPHA    (1u << 8)
#define SPI_CMD_CPOL    (1u << 9)
#define SPI_CMD_TXMSBF  (1u << 12)
#define SPI_CMD_RXMSBF  (1u << 13)
#define SPI_STATUS0_DONE (1u << 0)

/*
 * TODO(BRINGUP) -- MUST MEASURE: the FIFO's depth is assumed to be 32 bytes, as on the MT6768 this
 * code came from; no read-only source states it for this controller. A TouchComm read is up to 64
 * bytes (SYNA_RD_CHUNK), so reads never go through the FIFO (see s3910_bus_read); commands stay at
 * or below 32. Measure by pushing 33..64-byte writes through spi_fifo() and watching SPI_STATUS0:
 * the longest length that completes without the DONE spin timing out is the real depth. Set
 * SPI_FIFO_BYTES to that number.
 */
#define SPI_FIFO_BYTES  32

#if S3910_SPI_MODE == 3
#define SPI_MODE_BITS   (SPI_CMD_CPHA | SPI_CMD_CPOL)
#else
#define SPI_MODE_BITS   0u
#endif

/*
 * The clock's half-periods live in CFG2 on this generation of the controller -- Linux calls it
 * "enhance timing" -- while CFG0 keeps only the chip select's setup and hold. Each field counts
 * ticks of the source clock and is stored one less than it counts.
 *
 * UNRESOLVED -- conflicting read-only evidence; neither rate is claimed as fact:
 *   - live DT: clk26m is a fixed-clock at 0x18cba80 = 26,000,000 Hz (phandle 0x02);
 *   - debugfs clk_summary: spi_sel / spi_ck / peraop_0_spi2_bclk read 208,000,000 Hz with
 *     enable count 0 (their default, ungated state);
 *   - live DT: spi-max-frequency = 0x4c4b40 = 5,000,000 Hz, the chip's ceiling.
 * Which parent SPI2 actually selects under XNU is UNVERIFIED. SPI_TICKS=3 gives 4.33 MHz ONLY IF
 * the controller ticks the 26 MHz source; if the 208 MHz parent is used directly, 3 ticks =
 * 34.7 MHz and would break the 5 MHz ceiling. MUST MEASURE the real SPI2 rate at the XNU handoff
 * (or with a logic analyser) before trusting SPI_TICKS, then adjust the tick count to stay under
 * 5 MHz.
 */
#define SPI_TICKS       3

/*
 * VERIFIED from live DT: mediatek,pad-select = 0 on spi2@11012000, i.e. CS0 active low (PAD_SEL 0),
 * and the pinmux places CS at GPIO110 function 1. The old "assumed pad" wording is settled. If a
 * bring-up ever sees no chip select at all, PAD_SEL is the field to revisit; if the pad has to be
 * driven by hand, that is pins_to_gpio() plus a pin_set(PIN_CS) around each transfer -- already
 * what spi_by_hand() does.
 */
static void
spi_clock_select(void)
{
	vm_offset_t top = ml_io_map(0x10000000, 0x1000);

	if (top == 0) {
		s3910_log("s3910: topckgen did not map; the SPI clock stays as the loader left it\n");
		return;
	}
	/* clk-mt6895.c: spi_sel is CLK_CFG_7 bits 16..18 over spi_parents, parent 0 = tck_26m_mx9_ck;
	 * the mux is written through CLR/SET and committed in CLK_CFG_UPDATE bit 30, as clk-mux.c does. */
	wr(top, 0x88, 0x7u << 16);
	wr(top, 0x84, 0x0u << 16);
	wr(top, 0x04, 1u << 30);
	__asm__ volatile ("dsb sy");
	s3910_log("s3910: spi_sel -> 26 MHz (CLK_CFG_7=%#x)\n", rd(top, 0x80));
}

static void
spi_setup(void)
{
	wr(spi, SPI_CMD, SPI_CMD_RST);
	wr(spi, SPI_CMD, 0);
	/* 26 MHz source / (2 * SPI_TICKS) = 4.33 MHz, under the chip's 5 MHz ceiling */
	wr(spi, SPI_CFG2, ((SPI_TICKS - 1) << 0) | ((SPI_TICKS - 1) << 16));
	wr(spi, SPI_CFG0, ((SPI_TICKS - 1) << 0) | ((SPI_TICKS - 1) << 16));
	/* the controller's own CS is routed to CS1 (unused); CS0 is driven by hand around a transfer */
	wr(spi, SPI_PAD_SEL, 1);
}

static unsigned stalls;

/* One FIFO burst, up to 32 bytes. The caller owns CS and has already run spi_setup(). */
static bool
spi_fifo_chunk(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	uint32_t words = (length + 3) / 4;

	if (length == 0 || length > SPI_FIFO_BYTES) {
		return false;
	}
	/* clear the previous burst's DONE and FIFO state; CS0 is a GPIO and stays where it is */
	wr(spi, SPI_CMD, SPI_CMD_RST);
	wr(spi, SPI_CMD, 0);
	/* mt6983-compatible SPI is an IPM design: reads are full duplex with the 0xff we shift out on
	 * MOSI, so HALF_DUPLEX_EN (CFG3 bit 3) must be clear; mtk_spi_prepare_transfer() does this. */
	wr(spi, 0x40, rd(spi, 0x40) & ~(1u << 3));
	wr(spi, SPI_CMD, SPI_MODE_BITS | SPI_CMD_TXMSBF | SPI_CMD_RXMSBF);
	wr(spi, SPI_CFG1, ((length - 1) << 16) | ((SPI_TICKS - 1) << 0));
	for (uint32_t word = 0; word < words; word++) {
		uint32_t value = 0;

		for (uint32_t byte = 0; byte < 4; byte++) {
			uint32_t at = word * 4 + byte;

			value |= (uint32_t)(tx && at < length ? tx[at] : 0xff) << (8 * byte);
		}
		wr(spi, SPI_TX_DATA, value);
	}
	wr(spi, SPI_CMD, rd(spi, SPI_CMD) | SPI_CMD_ACT);
	for (uint32_t spin = 0; !(rd(spi, SPI_STATUS0) & SPI_STATUS0_DONE); spin++) {
		if (spin > 200000) {
			return false;
		}
	}
	for (uint32_t word = 0; word < words; word++) {
		uint32_t value = rd(spi, SPI_RX_DATA);

		for (uint32_t byte = 0; byte < 4; byte++) {
			uint32_t at = word * 4 + byte;

			if (rx && at < length) {
				rx[at] = (uint8_t)(value >> (8 * byte));
			}
		}
	}
	return true;
}

/* One transfer through the FIFO: `length` bytes out of tx (0xff where tx is NULL) and as many in. */
static bool
spi_fifo(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	uint32_t words = (length + 3) / 4;

	if (length == 0 || length > SPI_FIFO_BYTES) {
		return false;
	}
	spi_setup();
	wr(spi, SPI_CMD, SPI_MODE_BITS | SPI_CMD_TXMSBF | SPI_CMD_RXMSBF);
	wr(spi, SPI_CFG1, ((length - 1) << 16) | ((SPI_TICKS - 1) << 0));

	for (uint32_t word = 0; word < words; word++) {
		uint32_t value = 0;

		for (uint32_t byte = 0; byte < 4; byte++) {
			uint32_t at = word * 4 + byte;

			value |= (uint32_t)(tx && at < length ? tx[at] : 0xff) << (8 * byte);
		}
		wr(spi, SPI_TX_DATA, value);
	}
	wr(spi, SPI_CMD, rd(spi, SPI_CMD) | SPI_CMD_ACT);

	for (uint32_t spin = 0; !(rd(spi, SPI_STATUS0) & SPI_STATUS0_DONE); spin++) {
		if (spin > 200000) {
			return false;
		}
	}
	for (uint32_t word = 0; word < words; word++) {
		uint32_t value = rd(spi, SPI_RX_DATA);

		for (uint32_t byte = 0; byte < 4; byte++) {
			uint32_t at = word * 4 + byte;

			if (rx && at < length) {
				rx[at] = (uint8_t)(value >> (8 * byte));
			}
		}
	}
	return true;
}

/*
 * The same transfer with the four pins driven by hand: the clock idles at the level the mode asks
 * for, the data changes on the edge that leads and is read on the one that follows. Slower, and
 * needs nothing of the controller to be right, which is what makes it the answer when the
 * controller sulks -- and the only way to read more than the FIFO holds in one chip-select cycle.
 */
static void
spi_by_hand(const uint8_t *tx, uint8_t *rx, uint32_t length, uint32_t gap_us)
{
	pins_to_gpio();
	pin_set(PIN_CS, false);
	pin_settle();

	for (uint32_t at = 0; at < length; at++) {
		uint8_t out = tx ? tx[at] : 0xff, in = 0;

		for (int bit = 7; bit >= 0; bit--) {
			uint8_t answer;

			pin_set(PIN_MO, (out >> bit) & 1);
			pin_settle();                   /* the data is stable before the leading edge */
#if S3910_SPI_MODE == 3
			pin_set(PIN_CLK, false);        /* leading edge; the clock idles high */
			pin_settle();
			pin_set(PIN_CLK, true);         /* trailing edge: the chip's bit is on the line */
			pin_settle();
			answer = pin_get(PIN_MI) ? 1 : 0;
#else
			pin_set(PIN_CLK, true);         /* leading edge; the clock idles low */
			pin_settle();
			answer = pin_get(PIN_MI) ? 1 : 0;
			pin_set(PIN_CLK, false);        /* trailing edge */
			pin_settle();
#endif
			in = (uint8_t)((in << 1) | answer);
		}
		if (rx) {
			rx[at] = in;
		}
		if (gap_us) {
			delay(gap_us);
		}
	}
	pin_set(PIN_CS, true);
	pin_settle();
	pins_to_spi();
}

/*
 * Reading is done by hand, with twenty microseconds after every byte: that is the way the loader
 * reads this family of chips, while through the controller -- bytes back to back, and no way to hold
 * the chip select across two FIFO loads -- a 64-byte message would arrive in pieces the chip never
 * meant as separate reads.
 *
 * TODO(BRINGUP) -- MUST MEASURE: once the FIFO depth is confirmed (see SPI_FIFO_BYTES), a read of
 * up to that many bytes could go through it; the protocol's 64-byte chunk cannot unless the chip
 * select can be held low across two FIFO loads, which this controller's FIFO mode does not offer.
 * Until then every read stays by hand at READ_GAP_US.
 */
/*
 * THIS45: this was a fixed 20 us between read bytes, the ROM bootloader's requirement. The
 * application firmware is read by Android at 5 MHz (about 0.2 us a byte); with 20 us the host is
 * more than a hundred times slower and a 1256-byte raw frame takes 25 ms. The gap is a variable
 * now: the bootloader phase keeps 20 us, and the thread drops it to 0 once the chip is in
 * application mode, so the app's reports are drained at the speed Android does.
 */
static uint32_t read_gap_us = 20;
#define READ_GAP_US     read_gap_us

/* ---- the bus the protocol runs on (SynaTcm.h: struct syna_bus) ---- */

/*
 * THIS23: write by hand as well. The controller's source clock is unverified (the DT calls it
 * 26 MHz, Android's clk_summary reads the mux at 208 MHz, and the boot chain leaves the mux
 * where it found it); at 208 MHz the FIFO's three ticks would clock commands out at 34.7 MHz,
 * seven times the chip's 5 MHz ceiling. The hand-driven path has no mux, no FIFO and no clock
 * gate to be wrong about, which is what the bring-up needs.
 */
static int use_controller = 1;

/*
 * One chip-select cycle through the controller: CS0 is a manual GPIO held low across every FIFO
 * burst, so a message longer than the 32-byte FIFO stays one message to the chip. The controller's
 * own CS is routed to CS1 (spi_setup) and is not connected to the chip.
 */
static bool
s3910_controller_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
	pins_to_spi_controller();
	pin_set(PIN_CS, false);
	pin_settle();
	for (size_t at = 0; at < len; at += SPI_FIFO_BYTES) {
		uint32_t n = (uint32_t)((len - at) > SPI_FIFO_BYTES ? SPI_FIFO_BYTES : (len - at));

		if (!spi_fifo_chunk(tx ? tx + at : NULL, rx ? rx + at : NULL, n)) {
			pin_set(PIN_CS, true);
			return false;
		}
	}
	pin_settle();
	pin_set(PIN_CS, true);
	return true;
}

static int
s3910_bus_write(__unused void *ctx, const uint8_t *tx, size_t len)
{
	if (len == 0) {
		return -1;
	}
	if (use_controller && s3910_controller_xfer(tx, NULL, len)) {
		return 0;
	}
	if (use_controller) {
		use_controller = 0;
		stalls++;
		s3910_log("s3910: SPI controller write failed; falling back to the pins\n");
	}
	spi_by_hand(tx, NULL, (uint32_t)len, 0);
	return 0;
}

static int
s3910_bus_read(__unused void *ctx, uint8_t *rx, size_t len)
{
	/* The protocol never asks for more than its read chunk, which is 64. */
	if (len == 0 || len > SYNA_RD_CHUNK) {
		return -1;
	}
	if (use_controller && s3910_controller_xfer(NULL, rx, len)) {
		return 0;
	}
	if (use_controller) {
		use_controller = 0;
		stalls++;
		s3910_log("s3910: SPI controller read failed; falling back to the pins\n");
	}
	spi_by_hand(NULL, rx, (uint32_t)len, READ_GAP_US);      /* clocks out 0xff */
	return 0;
}

static void
s3910_bus_sleep_ms(__unused void *ctx, unsigned ms)
{
	delay(ms * 1000);
}

static uint64_t
s3910_bus_now_ms(__unused void *ctx)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

/* ---- bringing the chip up ---- */

static struct syna_tcm tcm;

/*
 * A line about the failure, with the numbers that tell the failures apart: no messages at all means
 * the bus is not talking (mode, wiring, power); messages whose marker is wrong means the bits are
 * arriving in the wrong phase (the other SPI mode); a timeout after good messages means the chip is
 * there but does not like the command.
 */
static void
s3910_setup_failed(int error)
{
	s3910_log("s3910: setup stopped at %d after %u messages (%u bad markers, %u bad padding, "
	    "%u bad continuations, %u too long; last header %02x %02x %02x %02x)\n",
	    error, tcm.messages, tcm.bad_marker, tcm.bad_padding, tcm.bad_continued, tcm.too_long,
	    tcm.last_header[0], tcm.last_header[1], tcm.last_header[2], tcm.last_header[3]);
	if (tcm.messages == 0) {
		s3910_log("s3910: nothing came back at all -- check the rails, the reset line, "
		    "the pinmux and the write path\n");
	} else if (tcm.bad_marker != 0) {
		s3910_log("s3910: the bus answers but not with a marker -- the bits are in the "
		    "wrong phase\n");
	}
	if (error == SYNA_ERR_MODE) {
		s3910_log("s3910: the chip answered in mode %u, not application (version %u, part %.16s)\n",
		    tcm.mode, tcm.version, tcm.part);
	}
}

void
hakios_s3910_panel_reset(void)
{
	/* jdi_prepare(): reset high 5 ms, low 5 ms, high 15 ms; the panel's reset is active high. */
	if (gpio == 0) {
		return;
	}
	pin_mode(PIN_PANEL_RST, PIN_FUNC_GPIO);
	pin_set(PIN_PANEL_RST, true);
	pin_dir(PIN_PANEL_RST, true);
	delay(5000);
	pin_set(PIN_PANEL_RST, false);
	delay(5000);
	pin_set(PIN_PANEL_RST, true);
	delay(15000);
	__asm__ volatile ("dsb sy");
}

void
hakios_s3910_iris_reset(void)
{
	/* jdi_prepare(): IRIS pw-reset low 1 ms, then high 2 ms. */
	if (gpio == 0) {
		return;
	}
	pin_mode(PIN_IRIS_RST, PIN_FUNC_GPIO);
	pin_set(PIN_IRIS_RST, false);
	pin_dir(PIN_IRIS_RST, true);
	delay(1000);
	pin_set(PIN_IRIS_RST, true);
	delay(2000);
	__asm__ volatile ("dsb sy");
}

/*
 * The order the protocol asks for, and SynaTcm.c performs: IDENTIFY (0x02), then the chip must
 * already be in application mode (0x01) -- it boots from its own flash, so there is no firmware to
 * download and no way to put it there from this kernel -- then GET_APP_INFO (0x20) for the size and
 * the object count, the touch report configuration (0x25, replaced with the default one by 0x26 if
 * it carries no coordinates), and ENABLE_REPORT (0x05) for touch reports.
 */
static bool
s3910_setup(void)
{
	int error;

	memset(&tcm, 0, sizeof tcm);
	tcm.bus.ctx = NULL;
	tcm.bus.write = s3910_bus_write;
	tcm.bus.read = s3910_bus_read;
	tcm.bus.sleep_ms = s3910_bus_sleep_ms;
	tcm.bus.now_ms = s3910_bus_now_ms;

	s3910_log("s3910: reset, then the protocol; mode %u, writes by hand\n", S3910_SPI_MODE);
	s3910_rails_on();
	pins_init();
	pins_to_gpio();                 /* the pins idle before the controller takes them */
	s3910_reset();
	s3910_log("s3910: first reset done; 1 s before the second (vendor separates them)\n");
	delay(1000000);
	s3910_reset();
	s3910_log("s3910: after reset irq=%d rst=%d\n", pin_get(PIN_IRQ), pin_get(PIN_RST));
	pins_to_spi_controller();
	spi_clock_select();
	spi_setup();
	s3910_log("s3910: spi cfg0=%#x cfg1=%#x cfg2=%#x cmd=%#x status=%#x pad=%#x\n",
	    rd(spi, SPI_CFG0), rd(spi, SPI_CFG1), rd(spi, SPI_CFG2), rd(spi, SPI_CMD),
	    rd(spi, SPI_STATUS0), rd(spi, SPI_PAD_SEL));
	s3910_log("s3910: gpio mode 3d0=%#x 3e0=%#x 400=%#x 4a0=%#x; "
	    "dir 3=%#x 4=%#x 6=%#x; din 3=%#x 4=%#x 6=%#x\n",
	    rd(gpio, 0x3d0), rd(gpio, 0x3e0), rd(gpio, 0x400), rd(gpio, 0x4a0),
	    rd(gpio, 0x004 + 0x10 * 3), rd(gpio, 0x004 + 0x10 * 4), rd(gpio, 0x004 + 0x10 * 6),
	    rd(gpio, 0x200 + 0x10 * 3), rd(gpio, 0x200 + 0x10 * 4), rd(gpio, 0x200 + 0x10 * 6));

	error = syna_setup(&tcm);
	if (error) {
		s3910_setup_failed(error);
		return false;
	}
	s3910_log("s3910: %s, version %u, mode %u, app status %u, %u x %u, %u objects\n",
	    tcm.part, tcm.version, tcm.mode, tcm.app_status, tcm.max_x, tcm.max_y,
	    tcm.max_objects);
	return true;
}

/* The vendor configuration, after the pre-config raw window. */
static bool
s3910_configure(void)
{
	const int error = syna_config(&tcm);

	if (error) {
		s3910_log("s3910: configure stopped at %d\n", error);
		return false;
	}
	s3910_log("s3910: config %u bytes%s\n", tcm.config_len,
	    tcm.config_replaced ? " (the default one installed)" : "");
	s3910_log("s3910: config head %02x %02x %02x %02x %02x %02x %02x %02x\n",
	    tcm.config[0], tcm.config[1], tcm.config[2], tcm.config[3], tcm.config[4],
	    tcm.config[5], tcm.config[6], tcm.config[7]);
	s3910_log("s3910: dc gesture=%u freq=%u no-doze=%u hold=%u grip=%u fingers=%u "
	    "disable-hsync=%u lbp=%u error=%u noise=%u charger=%u low-temp=%u\n",
	    tcm.dc_gesture, tcm.dc_freq, tcm.dc_doze, tcm.dc_hold, tcm.dc_grip,
	    tcm.dc_fingers, tcm.dc_hsync, tcm.dc_lbp, tcm.dc_error, tcm.dc_noise,
	    tcm.dc_charger, tcm.dc_lowtemp);
	s3910_log("s3910: reports so far touch=%u hbp=%u log=%u other=%u\n",
	    tcm.rpt_touch, tcm.rpt_hbp, tcm.rpt_log, tcm.rpt_other);
	return true;
}

/* ---- what a touch report holds ---- */

#define PANEL_W         1080            /* touchpanel,display-coords */
#define PANEL_H         2412
#define MAX_FINGERS     10              /* inject.c carries no more, and wants the number under 10 */

/* The driver works in the display's pixels; /dev/hakios-touch carries 0..65535 (sys/hakios.input.h). */
static uint32_t
touch_x(uint32_t px)
{
	return px >= PANEL_W ? 65535u : (uint32_t) ((uint64_t) px * 65535u / (PANEL_W - 1));
}

static uint32_t
touch_y(uint32_t py)
{
	return py >= PANEL_H ? 65535u : (uint32_t) ((uint64_t) py * 65535u / (PANEL_H - 1));
}

/*
 * VERIFIED from live DT: touchpanel,panel-coords = 4320 x 9648 (the raw panel) and
 * touchpanel,display-coords = 1080 x 2412 (the picture). GET_APP_INFO reports the firmware's own
 * space in max_x/max_y; the code below scales whatever that is to the 1080 x 2412 display pixels,
 * so either the raw 4320 x 9648 space or the display space lands correctly. s3910_setup() prints
 * max_x/max_y as the sanity check: if the first bring-up shows touches cramped or wandering,
 * compare that line first.
 */
static uint32_t
panel_x(uint32_t x)
{
	if (!tcm.max_x || tcm.max_x == PANEL_W) {
		return x < PANEL_W ? x : PANEL_W - 1;
	}
	x = (uint32_t)((uint64_t)x * PANEL_W / tcm.max_x);
	return x < PANEL_W ? x : PANEL_W - 1;
}

static uint32_t
panel_y(uint32_t y)
{
	if (!tcm.max_y || tcm.max_y == PANEL_H) {
		return y < PANEL_H ? y : PANEL_H - 1;
	}
	y = (uint32_t)((uint64_t)y * PANEL_H / tcm.max_y);
	return y < PANEL_H ? y : PANEL_H - 1;
}

static uint32_t fit;                    /* boot-arg fbfit: how the picture sits on the panel */

/*
 * TODO(BRINGUP) -- MUST MEASURE: fit 0 (the whole panel is the picture) is the default assumption;
 * the display driver's actual placement on this phone has not been read. fit 1 is 1080 x 2338 in
 * the middle of the panel, 37 rows above and below; fit 2 is 1113 x 2412, 16 columns cut off each
 * side. To settle it, read the display driver's panel/letterbox placement (or compare a known
 * on-screen target against injected touches) and pick the matching fit. Fit 3 of the TD4160 driver
 * is deliberately absent: its crop goes negative on a panel this shape and wraps around in uint32.
 */
#define PICTURE_H       (PANEL_W * 2436 / 1125)
#define PICTURE_TOP     ((PANEL_H - PICTURE_H) / 2)
#define PICTURE_W       (PANEL_H * 1125 / 2436)
#define PICTURE_CROP    ((PICTURE_W - PANEL_W) / 2)

static uint32_t
picture_x(uint32_t x)
{
	if (fit != 2) {
		return x * 65535 / (PANEL_W - 1);
	}
	return (x + PICTURE_CROP) * 65535 / (PICTURE_W - 1);
}

static uint32_t
picture_y(uint32_t y)
{
	if (fit != 1) {
		return y * 65535 / (PANEL_H - 1);
	}
	if (y <= PICTURE_TOP) {
		return 0;
	}
	y -= PICTURE_TOP;
	return y >= PICTURE_H ? 65535 : y * 65535 / (PICTURE_H - 1);
}

static bool down[MAX_FINGERS];
static unsigned reports, touches;
static uint32_t last_x, last_y;
static uint32_t irq_lows, irq_falls, irq_rises;

/*
 * A report turned into what /dev/redwood-touch wants: a landing and a lifting of its own rather than
 * a state to be compared, and the position across the display rather than in the panel's own
 * pixels. A finger the report no longer mentions has lifted.
 *
 * syna_parse_touch() has already unpacked the payload into tcm.objects[], one entry per finger the
 * configuration's index field names (array position = finger number), status 0 for a finger that is
 * not there. A finger gets DOWN the first time it is seen and MOVE after that -- never a MOVE or an
 * UP without a DOWN, which is what the reader on the other side requires.
 */
static void
report(void)
{
	bool seen[MAX_FINGERS] = { false };
	unsigned count = tcm.max_objects;

	if (count > MAX_FINGERS) {
		count = MAX_FINGERS;
	}
	if (count > SYNA_MAX_OBJECTS) {
		count = SYNA_MAX_OBJECTS;
	}
	for (unsigned which = 0; which < count; which++) {
		const struct syna_object *object = &tcm.objects[which];
		uint32_t x, y;

		if (object->status == 0) {
			continue;               /* that one has lifted, or was not in this report */
		}
		x = panel_x(object->x);
		y = panel_y(object->y);
		last_x = x;
		last_y = y;
		seen[which] = true;
		touches++;
		hakios_touch_post(down[which] ? HAKIOS_TOUCH_MOVE : HAKIOS_TOUCH_DOWN, which,
		    touch_x(picture_x(x)), touch_y(picture_y(y)));
		down[which] = true;
	}
	for (unsigned which = 0; which < MAX_FINGERS; which++) {
		if (down[which] && !seen[which]) {
			hakios_touch_post(HAKIOS_TOUCH_UP, which,
			    touch_x(picture_x(last_x)), touch_y(picture_y(last_y)));
			down[which] = false;
		}
	}
	reports++;
}

/*
 * THIS30: xaga's Novatek bring-up learned that the interrupt line can pulse for less than the
 * driver's sampling gap, and that a spin loop is the only sampler fast enough to see every edge.
 * The xaga commit "touching the screen now works" records the same measurement: Android's EINT
 * counted thirty-five thousand edges while a 100 us sampler saw a line that never moved. Count
 * the edges here, and read only when the line is actually asserted.
 */
static void
s3910_state(const char *tag, uint32_t seconds)
{
	s3910_log("s3910: t=%us %s irq=%s falls=%u rises=%u lows=%u messages=%u bad=%u "
	    "reports=%u codes touch=%u hbp=%u log=%u other=%u\n",
	    seconds, tag, pin_get(PIN_IRQ) ? "idle" : "asserted",
	    irq_falls, irq_rises, irq_lows, tcm.messages, tcm.bad_marker, reports,
	    tcm.rpt_touch, tcm.rpt_hbp, tcm.rpt_log, tcm.rpt_other);
}

/*
 * THIS42: one raw-image window, the vendor's debug order (NO_DOZE=1, 20 ms, REPORT_RAW), used
 * twice: once right after the chip reached application mode and once after the vendor config.
 * The image's fingerprint says whether the scan is alive on each side of the configuration.
 */
static int
s3910_raw_window(const char *tag, uint32_t ms)
{
	const uint8_t raw = SYNA_REPORT_RAW;
	int enabled;
	uint64_t end;

	syna_dc(&tcm, SYNA_DC_NO_DOZE, 1);
	delay(20000);
	tcm.r_frames = tcm.r_changes = tcm.r_len = tcm.r_hash = tcm.r_nz = 0;
	tcm.r_min = tcm.r_max = 0;
	enabled = syna_command(&tcm, SYNA_CMD_ENABLE_REPORT, &raw, 1);
	s3910_log("s3910: raw window %s: enable %d\n", tag, enabled);
	if (!enabled) {
		end = s3910_bus_now_ms(NULL) + ms;
		while (s3910_bus_now_ms(NULL) < end) {
			if (pin_get(PIN_IRQ)) {
				delay(1000);
				continue;
			}
			if (syna_recv(&tcm)) delay(1000);
		}
		s3910_log("s3910: raw window %s: frames=%u hash=%08x chg=%u min=%u max=%u nz=%u\n",
		    tag, tcm.r_frames, tcm.r_hash, tcm.r_changes,
		    tcm.r_min, tcm.r_max, tcm.r_nz);
		(void)syna_command(&tcm, SYNA_CMD_DISABLE_REPORT, &raw, 1);
	}
	syna_dc(&tcm, SYNA_DC_NO_DOZE, 0);
	return tcm.r_changes > 0 || tcm.r_max > 12288;
}

/*
 * THIS47: the vendor's production test (CMD_PRODUCTION_TEST 0x2a, one test-code byte)
 * forces the AFE to measure without the normal scan.  TYPE_RAW_CAP/FULLRAW_CAP return
 * the mutual/full raw image, TYPE_DELTA_NOISE the signed delta.  If these are live while
 * the 0x13 report is a fixed fill, the AFE is alive and the scan engine is gated; if they
 * are the same fill/error, the AFE itself is not converting.
 */
static void
s3910_prod_test(const char *tag, uint8_t code, int is_signed)
{
	uint8_t out = code;
	const int rc = syna_command(&tcm, SYNA_CMD_PRODUCTION_TEST, &out, 1);
	uint32_t hash = 2166136261u, nz = 0;
	int32_t lo = 0x7fffffff, hi = -0x7fffffff;
	const unsigned values = tcm.payload_len / 2;

	s3910_log("s3910: prod %s (%#x): rc=%d len=%u head=%02x %02x %02x %02x\n",
	    tag, code, rc, tcm.payload_len, tcm.payload[0], tcm.payload[1],
	    tcm.payload[2], tcm.payload[3]);
	if (rc || tcm.payload_len < 2) return;
	for (unsigned i = 0; i + 1 < tcm.payload_len; i += 2) {
		const uint16_t u = (uint16_t)le16(tcm.payload + i);
		const int32_t v = is_signed ? (int16_t)u : (int32_t)u;

		hash = (hash ^ tcm.payload[i]) * 16777619u;
		hash = (hash ^ tcm.payload[i + 1]) * 16777619u;
		if (u) ++nz;
		if (v < lo) lo = v;
		if (v > hi) hi = v;
	}
	s3910_log("s3910: prod %s: values=%u hash=%08x min=%d max=%d nz=%u\n",
	    tag, values, hash, (int)lo, (int)hi, nz);
}

/* ---- the thread that watches the line ---- */

/*
 * Not from interrupt context: hakios_touch_post() takes a lock and wakes the reader, and the header
 * says so. That is one of the reasons this is a thread and not an interrupt handler -- the other is
 * that the protocol itself is polled (syna_recv reads when asked, nothing pushes).
 */
static void
s3910_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t poll_us = 50;
	uint32_t setup_delay_ms = 10000;
	uint64_t started, next;

	s3910_log("s3910: thread start\n");
	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	PE_parse_boot_argn("touch_setup_delay_ms", &setup_delay_ms, sizeof(setup_delay_ms));
	PE_parse_boot_argn("fbfit", &fit, sizeof(fit));
	if (poll_us < 10 || poll_us > 100000) {
		poll_us = 50;
	}
	if (setup_delay_ms > 60000) {
		setup_delay_ms = 60000;
	}
	spi = ml_io_map(SPI2_PHYS, SPI2_SIZE);
	gpio = ml_io_map(GPIO_PHYS, GPIO_SIZE);
	s3910_log("s3910: spi=%p gpio=%p\n", (void *)spi, (void *)gpio);
	if (spi == 0 || gpio == 0) {
		s3910_log("s3910: the SPI or GPIO window did not map; nothing to try\n");
		for (;;) {
			delay(1000000);
		}
	}
	/*
	 * THIS53: one transport now, the SPI2 controller. If its first identify does not parse (the
	 * clock mux or FIFO wrong), fall back to the pins once and say so; no panel replay, no stages.
	 */
	s3910_rails_on();
	hakios_s3910_rails_on = 1;
	if (setup_delay_ms) {
		s3910_log("s3910: waiting %u ms for the display before bringing the chip up\n",
		    setup_delay_ms);
		delay(setup_delay_ms * 1000);
	}
	if (!s3910_setup()) {
		if (use_controller) {
			s3910_log("s3910: the controller setup failed; retrying once with the pins\n");
			use_controller = 0;
			if (s3910_setup()) {
				goto setup_ok;
			}
		}
		s3910_log("s3910: the chip did not come up; the touch screen stays silent\n");
		for (;;) {
			delay(1000000);
		}
	}
setup_ok:
	s3910_log("s3910: the interrupt line is sampled every %u us\n", poll_us);
	/* the bootloader is done; the application firmware is read at Android's pace */
	read_gap_us = 0;
	s3910_log("s3910: application read gap %u us\n", read_gap_us);
	{
		const uint64_t listen_end = s3910_bus_now_ms(NULL) + 2000;

		while (s3910_bus_now_ms(NULL) < listen_end) {
			if (pin_get(PIN_IRQ)) { delay(1000); continue; }
			(void)syna_recv(&tcm);
		}
		s3910_log("s3910: silent listen 2 s: messages=%u raw_frames=%u touch=%u\n",
		    tcm.messages, tcm.r_frames, tcm.rpt_touch);
	}
	s3910_raw_window("pre", 5000);
	if (!s3910_configure()) {
		s3910_log("s3910: the vendor configuration failed; the raw image was still sampled\n");
	}
	s3910_raw_window("post", 5000);
	{
		const uint8_t report = SYNA_REPORT_TOUCH;
		const int wake = syna_command(&tcm, SYNA_CMD_EXIT_DEEP_SLEEP, NULL, 0);

		s3910_log("s3910: exit deep sleep: %d\n", wake);
		if (!wake) {
			tcm.bus.sleep_ms(tcm.bus.ctx, 100);
			s3910_log("s3910: touch report 0x11: %d\n",
			    syna_command(&tcm, SYNA_CMD_ENABLE_REPORT, &report, 1));
		}
		s3910_raw_window("wake", 5000);
	}
	s3910_prod_test("rawcap", SYNA_TEST_RAW_CAP, 0);
	s3910_prod_test("fullraw", SYNA_TEST_FULLRAW_CAP, 0);
	s3910_prod_test("hybridraw", SYNA_TEST_HYBRIDRAW_CAP, 0);
	s3910_prod_test("delta", SYNA_TEST_DELTA_NOISE, 1);
	s3910_raw_window("posttest", 5000);
	started = s3910_bus_now_ms(NULL);
	next = started + 10000;
	for (;;) {
		uint32_t spins = 0;

		/*
		 * The wait for an assertion is the sampler. Sleeping 500 us after each pass, as
		 * THIS27/28 did, misses a pulse shorter than the sleep; the xaga driver made the
		 * same change for the same reason.
		 */
		while (pin_get(PIN_IRQ)) {
			if (++spins >= 1000) {
				uint64_t now_ms;

				spins = 0;
				now_ms = s3910_bus_now_ms(NULL);
				if (now_ms >= next) {
					s3910_state("waiting", (uint32_t)((now_ms - started) / 1000));
					next = now_ms + 10000;
				}

			}
			delay(poll_us);
		}
		irq_falls++;
		/*
		 * Nothing is read while the line is high: reading one that has nothing to say puts
		 * its side of the bus out of step, and then the next real report cannot be read
		 * either.
		 */
		while (!pin_get(PIN_IRQ)) {
			int error;

			irq_lows++;
			error = syna_recv(&tcm);
			if (error) {
				/*
				 * Out of step with the chip: let the next assertion start afresh,
				 * but do not hammer a line that is stuck low.
				 */
				delay(1000);
				break;
			}
			if (tcm.code == SYNA_REPORT_TOUCH) {
				if (syna_parse_touch(&tcm) == 0) {
					report();
				}
			}
		}
		irq_rises++;
	}
}

void
hakios_s3910_init(void)
{
	uint32_t which = 0;
	thread_t thread;
	int parsed = PE_parse_boot_argn("touchscreen", &which, sizeof(which));

	s3910_log("s3910: init parsed=%d which=%u\n", parsed, which);
	/* THIS23: force the thread for the bring-up test; the gate moves to the boot arg later. */
	if (kernel_thread_start(s3910_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		s3910_log("s3910: cannot start the thread that reads the touch screen\n");
	}
}
