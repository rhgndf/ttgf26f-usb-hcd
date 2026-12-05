// selftest.cpp - minimal USB host (enumeration, control/bulk transfers with
// NAK retry and data toggles) on top of instance H's host-mode registers.
// SPDX-License-Identifier: Apache-2.0
#include "selftest.h"

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <string>

namespace {

struct Xr {
    bool ok;          // false: no IRQ.DONE within the deadline
    uint8_t result;   // RESULT register
    uint8_t len;      // LEN (IN data)
    uint8_t pid() const { return result & 0x0f; }
    uint8_t err() const { return (result >> 4) & 7; }
};

class Host {
public:
    Host(Chip& h, GadgetZero& gz, const GadgetCfg& cfg, int verbose, SelftestResult& r)
        : h_(h), gz_(gz), cfg_(cfg), verbose_(verbose), r_(r) {}
    void run();

private:
    Chip& h_;
    GadgetZero& gz_;
    GadgetCfg cfg_;
    int verbose_;
    SelftestResult& r_;
    uint8_t addr_ = 0;
    int mps0_ = 64;

    bool check(bool ok, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
    Xr xact(int op, int ep, bool d1, const uint8_t* out, int outlen, uint8_t* in);
    int control(uint8_t rt, uint8_t req, uint16_t wv, uint16_t wi, uint16_t wl,
                uint8_t* data, int* actual);
    int get_desc(uint16_t wv, uint16_t wl, uint8_t* buf, int* actual) {
        return control(0x80, 0x06, wv, 0, wl, buf, actual);
    }
    int bulk_out(int ep, bool& tog, const uint8_t* d, int n);
    int bulk_in(int ep, bool& tog, uint8_t* buf, int* actual);
    bool wait_attach(int ms = 20);
    bool wait_detach(int ms);
    void bus_reset();
    bool check_in_packets(int ep, bool& tog, int count, const char* what);
    int try_xfer(int ep, bool in, bool& tog, uint8_t* buf, int* n);
    void concurrent(bool int_in, int ms);
    std::string utf16(const uint8_t* d, int n);
    uint64_t now() const { return h_.sim.cycle; }
};

const char* errname(int e) {
    switch (e) {
    case 0: return "OK";
    case -EPIPE: return "STALL";
    case -ETIMEDOUT: return "TIMEOUT";
    case -EIO: return "IO error";
    default: return "?";
    }
}

bool Host::check(bool ok, const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    fprintf(stderr, "[%10.3f ms] selftest: [%s] %s\n", h_.sim.ms(), ok ? "PASS" : "FAIL", buf);
    (ok ? r_.passed : r_.failed)++;
    return ok;
}

// One host transaction: load OUT/SETUP data, write ADDR+CMD, wait for DONE.
Xr Host::xact(int op, int ep, bool d1, const uint8_t* out, int outlen, uint8_t* in) {
    r_.xacts++;
    if (op != OP_IN_TX) {   // LEN (resets the pointer) then DATA burst
        uint8_t b[65];
        b[0] = (uint8_t)outlen;
        if (outlen) memcpy(b + 1, out, outlen);
        h_.wr_burst(R_LEN, b, 1 + outlen);
    }
    uint8_t ac[2] = {addr_, mk_cmd(op, ep, d1)};
    h_.wr_burst(R_ADDR, ac, 2);
    uint64_t deadline = now() + 3 * CYC_PER_MS;
    for (;;) {
        if (now() >= deadline || !h_.wait_int(deadline - now())) {
            h_.sim.log("H", "no DONE for op %d ep %d", op, ep);
            return {false, 0, 0};
        }
        uint8_t r[7];   // IRQ IRQ_EN ADDR CMD RESULT TOKEN LEN
        h_.rd_burst(R_IRQ, r, 7);
        h_.wr(R_IRQ, r[0] & (IRQ_DONE | IRQ_LINE));
        if (!(r[0] & IRQ_DONE)) continue;
        Xr x{true, r[4], (uint8_t)(r[6] & 0x7f)};
        if (op == OP_IN_TX && x.err() == 0 && (x.pid() == PID_DATA0 || x.pid() == PID_DATA1) && x.len)
            h_.rd_burst(R_DATA, in, std::min<int>(x.len, 64));
        if (verbose_ >= 2)
            h_.sim.log("H", "xact op %d ep %d DATA%d -> RESULT 0x%02x len %u", op, ep, d1, x.result, x.len);
        return x;
    }
}

int Host::control(uint8_t rt, uint8_t req, uint16_t wv, uint16_t wi, uint16_t wl,
                  uint8_t* data, int* actual) {
    uint8_t s[8] = {rt, req, (uint8_t)wv, (uint8_t)(wv >> 8), (uint8_t)wi, (uint8_t)(wi >> 8),
                    (uint8_t)wl, (uint8_t)(wl >> 8)};
    if (actual) *actual = 0;
    // SETUP is never NAKed; while the device is between ops it does not
    // answer at all (RESULT.ERR=TIMEOUT): retry like a host's 3-strikes
    for (int tries = 0;; tries++) {
        Xr x = xact(OP_SETUP_IDLE, 0, false, s, 8, nullptr);
        if (!x.ok) return -ETIMEDOUT;
        if (x.err() == 0 && x.pid() == PID_ACK) break;
        if (tries >= 20) return -EIO;
        r_.setup_retries++;
    }
    bool in = rt & 0x80, tog = true;
    int done = 0, errs = 0;
    uint64_t deadline = now() + 100 * CYC_PER_MS;
    // data stage
    while (wl && done < wl) {
        if (now() > deadline) return -ETIMEDOUT;
        Xr x;
        int n = 0;
        if (in) {
            uint8_t pkt[64];
            x = xact(OP_IN_TX, 0, tog, nullptr, 0, pkt);
            if (!x.ok) return -ETIMEDOUT;
            if (x.err() == 0 && (x.pid() == PID_DATA0 || x.pid() == PID_DATA1)) {
                if ((x.pid() == PID_DATA1) != tog) { r_.dups++; continue; }   // retransmission
                tog = !tog;
                n = std::min<int>(x.len, wl - done);
                memcpy(data + done, pkt, n);
                done += n;
                if (x.len < mps0_) break;   // short packet ends the data stage
                continue;
            }
        } else {
            n = std::min(mps0_, wl - done);
            x = xact(OP_OUT_RX, 0, tog, data + done, n, nullptr);
            if (!x.ok) return -ETIMEDOUT;
            if (x.err() == 0 && x.pid() == PID_ACK) { tog = !tog; done += n; continue; }
        }
        if (x.err() == 0 && x.pid() == PID_NAK) { r_.naks++; continue; }
        if (x.err() == 0 && x.pid() == PID_STALL) return -EPIPE;
        r_.errors++;
        if (++errs >= 3) return -EIO;
    }
    // status stage: opposite direction (IN if no data), DATA1, zero length
    for (errs = 0;;) {
        if (now() > deadline) return -ETIMEDOUT;
        uint8_t pkt[64];
        Xr x = (in && wl) ? xact(OP_OUT_RX, 0, true, nullptr, 0, nullptr)
                          : xact(OP_IN_TX, 0, true, nullptr, 0, pkt);
        if (!x.ok) return -ETIMEDOUT;
        if (x.err() == 0) {
            if (x.pid() == PID_NAK) { r_.naks++; continue; }
            if (x.pid() == PID_STALL) return -EPIPE;
            if (x.pid() == PID_ACK) break;
            if (x.pid() == PID_DATA1 && x.len == 0) break;
            if (x.pid() == PID_DATA0) { r_.dups++; continue; }
        }
        r_.errors++;
        if (++errs >= 3) return -EIO;
    }
    if (actual) *actual = done;
    return 0;
}

int Host::bulk_out(int ep, bool& tog, const uint8_t* d, int n) {
    uint64_t deadline = now() + 50 * CYC_PER_MS;
    for (int errs = 0; now() < deadline;) {
        Xr x = xact(OP_OUT_RX, ep, tog, d, n, nullptr);
        if (!x.ok) return -ETIMEDOUT;
        if (x.err() == 0 && x.pid() == PID_ACK) { tog = !tog; return 0; }
        if (x.err() == 0 && x.pid() == PID_NAK) { r_.naks++; continue; }
        if (x.err() == 0 && x.pid() == PID_STALL) return -EPIPE;
        r_.errors++;
        if (++errs >= 3) return -EIO;
    }
    return -ETIMEDOUT;
}

int Host::bulk_in(int ep, bool& tog, uint8_t* buf, int* actual) {
    uint64_t deadline = now() + 50 * CYC_PER_MS;
    for (int errs = 0; now() < deadline;) {
        Xr x = xact(OP_IN_TX, ep, tog, nullptr, 0, buf);
        if (!x.ok) return -ETIMEDOUT;
        if (x.err() == 0) {
            if (x.pid() == PID_NAK) { r_.naks++; continue; }
            if (x.pid() == PID_STALL) return -EPIPE;
            if (x.pid() == PID_DATA0 || x.pid() == PID_DATA1) {
                if ((x.pid() == PID_DATA1) != tog) { r_.dups++; continue; }
                tog = !tog;
                *actual = x.len;
                return 0;
            }
        }
        r_.errors++;
        if (++errs >= 3) return -EIO;
    }
    return -ETIMEDOUT;
}

std::string Host::utf16(const uint8_t* d, int n) {
    std::string s;
    for (int i = 2; i + 1 < n; i += 2) s += d[i + 1] ? '?' : (char)d[i];
    return s;
}

bool Host::wait_attach(int ms) {
    uint64_t deadline = now() + ms * CYC_PER_MS;
    while (now() < deadline) {
        uint8_t st = h_.rd(R_STATUS);
        if (!(st & ST_SE0_LONG) && (st & ST_DP) && !(st & ST_DM)) return true;
        h_.wait_int(CYC_PER_MS);
        h_.wr(R_IRQ, IRQ_LINE);
    }
    return false;
}

// D+ pulled low by the host's pull-downs: SE0 lasting > 2.6 us (SE0_LONG)
bool Host::wait_detach(int ms) {
    uint64_t deadline = now() + ms * CYC_PER_MS;
    while (now() < deadline) {
        if (h_.rd(R_STATUS) & ST_SE0_LONG) return true;
        h_.wait_int(CYC_PER_MS / 10);
        h_.wr(R_IRQ, IRQ_LINE);
    }
    return false;
}

// 2 ms bus reset, then SOFs
void Host::bus_reset() {
    h_.wr(R_CTRL, CTRL_HOST | CTRL_VBUS_EN | CTRL_FORCE_SE0);
    h_.delay_us(2000);
    h_.wr(R_CTRL, CTRL_HOST | CTRL_VBUS_EN | CTRL_SOF_EN);
    h_.delay_us(1000);
    h_.wr(R_IRQ, 0x0f);
}

// IN `count` packets from 0x81 / 0x82 with toggle `tog`; check the pattern.
static bool g_tog_in, g_tog_out;     // bulk 0x81 / 0x01
static bool g_itog_in, g_itog_out;   // interrupt 0x82 / 0x02
static bool good_pattern(const uint8_t* b, int n, int pattern) {
    for (int j = 0; j < n; j++)
        if (b[j] != (pattern == 1 ? (uint8_t)(j % 63) : 0)) return false;
    return true;
}
bool Host::check_in_packets(int ep, bool& tog, int count, const char* what) {
    int good = 0, rc = 0;
    for (int i = 0; i < count; i++) {
        uint8_t buf[64];
        int n = 0;
        rc = bulk_in(ep, tog, buf, &n);
        if (rc) break;
        bool ok = n == 64 && good_pattern(buf, n, cfg_.pattern);
        if (!ok) { check(false, "%s: packet %d bad (len %d, buf[1]=%d)", what, i, n, buf[1]); return false; }
        good++;
    }
    return check(good == count, "%s: %d/%d IN packets of 64 bytes, pattern %d ok%s%s",
                 what, good, count, cfg_.pattern, rc ? " -> " : "", rc ? errname(rc) : "");
}

// One transaction attempt, no retry: 1 = data moved (*n bytes for IN),
// 0 = NAK (or a dropped duplicate), <0 = STALL / error.
int Host::try_xfer(int ep, bool in, bool& tog, uint8_t* buf, int* n) {
    Xr x = in ? xact(OP_IN_TX, ep, tog, nullptr, 0, buf) : xact(OP_OUT_RX, ep, tog, buf, 64, nullptr);
    if (!x.ok) return -ETIMEDOUT;
    if (x.err()) { r_.errors++; return -EIO; }
    switch (x.pid()) {
    case PID_NAK: r_.naks++; return 0;
    case PID_STALL: return -EPIPE;
    case PID_ACK: if (in) return -EIO; tog = !tog; return 1;
    case PID_DATA0: case PID_DATA1:
        if (!in) return -EIO;
        if ((x.pid() == PID_DATA1) != tog) { r_.dups++; return 0; }
        tog = !tog;
        *n = x.len;
        return 1;
    default: return -EIO;
    }
}

// HCD-like schedule: a bulk IN stream on 0x81 retried immediately, while the
// interrupt endpoint (0x82 IN or 0x02 OUT) is polled once per bInterval = 4
// frames. The firmware must not let the bulk NAKs starve the interrupt poll.
void Host::concurrent(bool int_in, int ms) {
    uint8_t b[64] = {};
    int nbulk = 0, nint = 0, polls = 0, n = 0, err = 0;
    uint64_t end = now() + ms * CYC_PER_MS, next_poll = now();
    while (now() < end && !err) {
        if (now() >= next_poll) {
            polls++;
            int r = try_xfer(2, int_in, int_in ? g_itog_in : g_itog_out, b, &n);
            if (r < 0) err = r;
            if (r == 1 && (!int_in || (n == 64 && good_pattern(b, n, cfg_.pattern)))) nint++;
            next_poll = now() + 4 * CYC_PER_MS;
        }
        int r = try_xfer(1, true, g_tog_in, b, &n);
        if (r < 0) err = r;
        if (r == 1 && n == 64 && good_pattern(b, n, cfg_.pattern)) nbulk++;
    }
    check(!err && nint >= 3 && nbulk >= 3,
          "bulk IN stream + interrupt %s polled every 4 frames for %d ms: %d/%d polls served, %d bulk packets%s%s",
          int_in ? "IN 0x82" : "OUT 0x02", ms, nint, polls, nbulk, err ? " -> " : "", err ? errname(err) : "");
}

void Host::run() {
    uint8_t buf[4096];
    int n = 0, rc;

    // ---- host mode, attach, bus reset, SOF
    h_.wr(R_CTRL, CTRL_HOST | CTRL_VBUS_EN);
    h_.wr(R_IRQ, 0x0f);
    h_.wr(R_IRQ_EN, IRQ_DONE | IRQ_LINE);
    bool att = wait_attach();
    uint8_t st = h_.rd(R_STATUS);
    if (!check(att, "full-speed attach detected (STATUS=0x%02x)", st)) return;
    uint64_t resets0 = gz_.st.resets;
    bus_reset();
    check(gz_.st.resets > resets0, "device saw the 2 ms bus reset (%llu)", (unsigned long long)gz_.st.resets);
    uint8_t fr[2];
    h_.rd_burst(R_FRAME_L, fr, 2);
    check(fr[0] || fr[1], "SOFs running (frame %u)", fr[0] | (fr[1] << 8));

    // ---- enumeration
    rc = get_desc(0x0100, 64, buf, &n);
    if (!check(rc == 0 && n >= 8, "GET_DESCRIPTOR(device, 64) at addr 0: %s, %d bytes, bMaxPacketSize0 %d",
               errname(rc), n, n >= 8 ? buf[7] : -1))
        return;
    mps0_ = buf[7];
    check(mps0_ == cfg_.ep0_mps, "bMaxPacketSize0 = %d (firmware %d)", mps0_, cfg_.ep0_mps);
    rc = control(0x00, 0x05, 5, 0, 0, nullptr, nullptr);
    if (!check(rc == 0, "SET_ADDRESS(5): %s", errname(rc))) return;
    addr_ = 5;
    h_.delay_us(200);
    rc = get_desc(0x0100, 18, buf, &n);
    uint16_t vid = buf[8] | (buf[9] << 8), pid = buf[10] | (buf[11] << 8);
    check(rc == 0 && n == 18 && vid == 0x0525 && pid == 0xa4a0 && buf[4] == 0xff && buf[17] == 1,
          "GET_DESCRIPTOR(device, 18) at addr 5: %s, %d bytes, %04x:%04x class 0x%02x",
          errname(rc), n, vid, pid, buf[4]);
    check(gz_.address() == 5, "device ADDR register = %u", gz_.address());

    rc = get_desc(0x0200, 9, buf, &n);
    int total = buf[2] | (buf[3] << 8);
    check(rc == 0 && n == 9 && total == 46, "GET_DESCRIPTOR(config, 9): %s, wTotalLength %d", errname(rc), total);
    rc = get_desc(0x0200, total, buf, &n);
    bool cfg_ok = rc == 0 && n == 46 && buf[5] == 1 && buf[9 + 5] == 0xff && buf[9 + 4] == 4 &&
                  buf[18 + 2] == 0x81 && buf[18 + 3] == 2 && buf[18 + 4] == 64 &&
                  buf[25 + 2] == 0x01 && buf[25 + 3] == 2 && buf[25 + 4] == 64 &&
                  buf[32 + 2] == 0x82 && buf[32 + 3] == 3 && buf[32 + 4] == 64 && buf[32 + 6] == 4 &&
                  buf[39 + 2] == 0x02 && buf[39 + 3] == 3 && buf[39 + 4] == 64 && buf[39 + 6] == 4;
    check(cfg_ok, "GET_DESCRIPTOR(config, %d): %s, %d bytes: vendor interface, bulk 0x81/0x01 64, "
          "interrupt 0x82/0x02 64 bInterval 4", total, errname(rc), n);
    rc = get_desc(0x0200, 255, buf, &n);
    check(rc == 0 && n == 46, "GET_DESCRIPTOR(config, 255) short read: %s, %d bytes", errname(rc), n);

    rc = get_desc(0x0300, 255, buf, &n);
    check(rc == 0 && n == 4 && buf[2] == 0x09 && buf[3] == 0x04, "string 0: langid %02x%02x", buf[3], buf[2]);
    for (int i = 1; i <= 3; i++) {
        rc = get_desc(0x0300 | i, 255, buf, &n);
        check(rc == 0 && n > 2 && buf[0] == n && buf[1] == 3, "string %d: \"%s\"", i, utf16(buf, n).c_str());
    }
    rc = get_desc(0x0304, 255, buf, &n);
    check(rc == -EPIPE, "string 4 -> %s (expect STALL)", errname(rc));
    rc = get_desc(0x0600, 10, buf, &n);
    check(rc == -EPIPE, "DEVICE_QUALIFIER -> %s (expect STALL)", errname(rc));
    rc = get_desc(0x0700, 9, buf, &n);
    check(rc == -EPIPE, "OTHER_SPEED_CONFIG -> %s (expect STALL)", errname(rc));
    rc = get_desc(0x0f00, 5, buf, &n);
    check(rc == -EPIPE, "BOS -> %s (expect STALL)", errname(rc));
    rc = get_desc(0x0201, 9, buf, &n);
    check(rc == -EPIPE, "config descriptor index 1 -> %s (expect STALL)", errname(rc));
    rc = control(0x80, 0x00, 0, 0, 2, buf, &n);
    check(rc == 0 && n == 2 && buf[0] == 1, "GET_STATUS(device) = %02x %02x", buf[0], buf[1]);
    rc = control(0x80, 0x08, 0, 0, 1, buf, &n);
    check(rc == 0 && n == 1 && buf[0] == 0, "GET_CONFIGURATION = %d (unconfigured)", buf[0]);

    rc = control(0x00, 0x09, 1, 0, 0, nullptr, nullptr);
    check(rc == 0 && gz_.configured(), "SET_CONFIGURATION(1): %s", errname(rc));
    g_tog_in = g_tog_out = g_itog_in = g_itog_out = false;
    rc = control(0x80, 0x08, 0, 0, 1, buf, &n);
    check(rc == 0 && n == 1 && buf[0] == 1, "GET_CONFIGURATION = %d", buf[0]);
    rc = control(0x81, 0x0a, 0, 0, 1, buf, &n);
    check(rc == 0 && n == 1 && buf[0] == 0, "GET_INTERFACE(0) = %d", buf[0]);
    rc = control(0x01, 0x0b, 0, 0, 0, nullptr, nullptr);
    check(rc == 0, "SET_INTERFACE(0, 0): %s", errname(rc));
    rc = control(0x81, 0x00, 0, 0, 2, buf, &n);
    check(rc == 0 && n == 2 && buf[0] == 0, "GET_STATUS(interface 0) = %02x %02x", buf[0], buf[1]);
    rc = control(0x82, 0x00, 0, 0x81, 2, buf, &n);
    check(rc == 0 && n == 2 && buf[0] == 0, "GET_STATUS(ep 0x81) = %02x (not halted)", buf[0]);
    rc = control(0x82, 0x00, 0, 0x03, 2, buf, &n);
    check(rc == -EPIPE, "GET_STATUS(ep 0x03, nonexistent) -> %s (expect STALL)", errname(rc));

    // ---- bulk
    uint64_t out0 = gz_.st.out_pkts[1];
    int sent = 0;
    for (int i = 0; i < 8; i++) {
        uint8_t d[64];
        for (int j = 0; j < 64; j++) d[j] = (uint8_t)(i * 64 + j);
        rc = bulk_out(1, g_tog_out, d, 64);
        if (rc) break;
        sent++;
    }
    check(sent == 8 && gz_.st.out_pkts[1] - out0 == 8, "bulk OUT 0x01: %d/8 packets ACKed, sink counted %llu%s%s",
          sent, (unsigned long long)(gz_.st.out_pkts[1] - out0), rc ? " -> " : "", rc ? errname(rc) : "");
    check_in_packets(1, g_tog_in, 8, "bulk IN 0x81");

    // ---- vendor control tests (usbtest test 14), after IN traffic so the
    // SETUPs land in the source buffer (exercises the reload path)
    for (int len : {100, 0, 300, 64}) {
        uint8_t w[512], rd[512];
        for (int j = 0; j < len; j++) w[j] = (uint8_t)(len + j);
        int a1 = 0, a2 = 0;
        int rc1 = control(0x40, 0x5b, 0, 0, len, w, &a1);
        memset(rd, 0xee, sizeof rd);
        int rc2 = control(0xc0, 0x5c, 0, 0, len, rd, &a2);
        check(rc1 == 0 && rc2 == 0 && a1 == len && a2 == len && memcmp(w, rd, len) == 0,
              "vendor 0x5b write %d + 0x5c read back: %s/%s, %d/%d bytes, data %s", len,
              errname(rc1), errname(rc2), a1, a2, memcmp(w, rd, len) ? "MISMATCH" : "match");
    }
    rc = control(0xc0, 0x5c, 1, 0, 4, buf, &n);
    check(rc == -EPIPE, "vendor 0x5c with wValue=1 -> %s (expect STALL)", errname(rc));
    rc = control(0xc0, 0x99, 0, 0, 4, buf, &n);
    check(rc == -EPIPE, "unknown vendor request 0x99 -> %s (expect STALL)", errname(rc));
    rc = control(0x80, 0x00, 0, 0, 2, buf, &n);
    check(rc == 0 && n == 2, "GET_STATUS(device) after STALL: %s", errname(rc));
    check_in_packets(1, g_tog_in, 4, "bulk IN after control traffic");

    // ---- halt on bulk IN 0x81
    rc = control(0x02, 0x03, 0, 0x81, 0, nullptr, nullptr);
    check(rc == 0, "SET_FEATURE(ENDPOINT_HALT, 0x81): %s", errname(rc));
    rc = control(0x82, 0x00, 0, 0x81, 2, buf, &n);
    check(rc == 0 && buf[0] == 1, "GET_STATUS(ep 0x81) = %02x (halted)", buf[0]);
    for (int i = 0; i < 2; i++) {
        rc = bulk_in(1, g_tog_in, buf, &n);
        check(rc == -EPIPE, "bulk IN while halted -> %s (expect STALL)", errname(rc));
    }
    rc = control(0x02, 0x01, 0, 0x81, 0, nullptr, nullptr);
    check(rc == 0, "CLEAR_FEATURE(ENDPOINT_HALT, 0x81): %s", errname(rc));
    g_tog_in = false;   // clear halt resets the toggle (usb_clear_halt)
    rc = control(0x82, 0x00, 0, 0x81, 2, buf, &n);
    check(rc == 0 && buf[0] == 0, "GET_STATUS(ep 0x81) = %02x (cleared)", buf[0]);
    check_in_packets(1, g_tog_in, 4, "bulk IN after clear halt (DATA0 first)");

    // ---- halt on bulk OUT 0x01
    uint8_t d[64] = {};
    rc = control(0x02, 0x03, 0, 0x01, 0, nullptr, nullptr);
    check(rc == 0, "SET_FEATURE(ENDPOINT_HALT, 0x01): %s", errname(rc));
    rc = bulk_out(1, g_tog_out, d, 64);
    check(rc == -EPIPE, "bulk OUT while halted -> %s (expect STALL)", errname(rc));
    rc = control(0x02, 0x01, 0, 0x01, 0, nullptr, nullptr);
    check(rc == 0, "CLEAR_FEATURE(ENDPOINT_HALT, 0x01): %s", errname(rc));
    g_tog_out = false;
    out0 = gz_.st.out_pkts[1];
    sent = 0;
    for (int i = 0; i < 4 && (rc = bulk_out(1, g_tog_out, d, 64)) == 0; i++) sent++;
    check(sent == 4 && gz_.st.out_pkts[1] - out0 == 4, "bulk OUT after clear halt: %d/4 ACKed, sink counted %llu",
          sent, (unsigned long long)(gz_.st.out_pkts[1] - out0));

    // ---- interleaved IN / OUT (re-arm switching both ways)
    int ok = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t b[64];
        int m = 0;
        if (bulk_out(1, g_tog_out, d, 64) == 0 && bulk_in(1, g_tog_in, b, &m) == 0 && m == 64) ok++;
    }
    check(ok == 4, "interleaved bulk OUT/IN: %d/4 pairs", ok);

    // ---- interrupt endpoints 0x82 (source) / 0x02 (sink)
    rc = control(0x82, 0x00, 0, 0x82, 2, buf, &n);
    check(rc == 0 && n == 2 && buf[0] == 0, "GET_STATUS(ep 0x82) = %02x (not halted)", buf[0]);
    uint64_t iout0 = gz_.st.out_pkts[2];
    sent = 0;
    for (int i = 0; i < 4 && (rc = bulk_out(2, g_itog_out, d, 64)) == 0; i++) sent++;
    check(sent == 4 && gz_.st.out_pkts[2] - iout0 == 4, "interrupt OUT 0x02: %d/4 ACKed, sink counted %llu",
          sent, (unsigned long long)(gz_.st.out_pkts[2] - iout0));
    check_in_packets(2, g_itog_in, 4, "interrupt IN 0x82");
    rc = control(0x02, 0x03, 0, 0x82, 0, nullptr, nullptr);
    int rc2 = bulk_in(2, g_itog_in, buf, &n);
    check(rc == 0 && rc2 == -EPIPE, "SET_FEATURE(HALT, 0x82): %s, interrupt IN -> %s (expect STALL)",
          errname(rc), errname(rc2));
    rc = control(0x02, 0x01, 0, 0x82, 0, nullptr, nullptr);
    g_itog_in = false;
    check(rc == 0, "CLEAR_FEATURE(HALT, 0x82): %s", errname(rc));
    check_in_packets(2, g_itog_in, 2, "interrupt IN after clear halt (DATA0 first)");
    rc = control(0x02, 0x03, 0, 0x02, 0, nullptr, nullptr);
    rc2 = bulk_out(2, g_itog_out, d, 64);
    int rc3 = control(0x82, 0x00, 0, 0x02, 2, buf, &n);
    check(rc == 0 && rc2 == -EPIPE && rc3 == 0 && buf[0] == 1,
          "SET_FEATURE(HALT, 0x02): %s, interrupt OUT -> %s (expect STALL), GET_STATUS = %02x",
          errname(rc), errname(rc2), buf[0]);
    rc = control(0x02, 0x01, 0, 0x02, 0, nullptr, nullptr);
    g_itog_out = false;
    rc2 = bulk_out(2, g_itog_out, d, 64);
    check(rc == 0 && rc2 == 0, "CLEAR_FEATURE(HALT, 0x02): %s, interrupt OUT (DATA0) -> %s",
          errname(rc), errname(rc2));
    concurrent(true, 40);
    concurrent(false, 40);

    // ---- unconfigure: EP1 must stop responding with data
    rc = control(0x00, 0x09, 0, 0, 0, nullptr, nullptr);
    int naks = 0;
    for (int i = 0; i < 5; i++) {
        Xr x = xact(OP_IN_TX, 1, false, nullptr, 0, buf);
        naks += x.ok && x.err() == 0 && x.pid() == PID_NAK;
    }
    check(rc == 0 && !gz_.configured() && naks == 5, "SET_CONFIGURATION(0): %s, IN EP1 NAKed %d/5",
          errname(rc), naks);
    rc = control(0x00, 0x09, 1, 0, 0, nullptr, nullptr);
    g_tog_in = g_tog_out = g_itog_in = g_itog_out = false;
    check(rc == 0 && gz_.configured(), "SET_CONFIGURATION(1) again: %s", errname(rc));
    check_in_packets(1, g_tog_in, 2, "bulk IN after reconfiguration");

    // ---- replug (vendor 0x5d): the device detaches for wValue ms after the
    // status stage, then attaches as a fresh device; a halt must not survive
    rc = control(0x02, 0x03, 0, 0x81, 0, nullptr, nullptr);
    check(rc == 0, "SET_FEATURE(HALT, 0x81) before replug: %s", errname(rc));
    rc = control(0x40, 0x5d, 2, 0, 0, nullptr, nullptr);   // 2 ms: clamped to 10 ms
    uint64_t t0 = now();
    bool gone = rc == 0 && wait_detach(5);
    uint64_t t1 = now();
    h_.wr(R_CTRL, CTRL_HOST | CTRL_VBUS_EN);   // port disabled: no SOFs
    bool back = gone && wait_attach(40);
    uint64_t t2 = now();
    double off_ms = (double)(t2 - t1) / CYC_PER_MS;
    check(rc == 0 && gone && back && off_ms > 9 && off_ms < 12,
          "vendor 0x5d replug (wValue 2 -> 10 ms floor): %s, SE0_LONG after %.3f ms, J again after %.3f ms",
          errname(rc), (double)(t1 - t0) / CYC_PER_MS, off_ms);
    check(gz_.address() == 0 && !gz_.configured(), "after replug: device address %u, %s", gz_.address(),
          gz_.configured() ? "configured" : "unconfigured");
    resets0 = gz_.st.resets;
    bus_reset();
    addr_ = 0;
    rc = get_desc(0x0100, 8, buf, &n);
    bool en = rc == 0 && n == 8 && buf[7] == cfg_.ep0_mps;
    rc = en ? control(0x00, 0x05, 6, 0, 0, nullptr, nullptr) : rc;
    if (rc == 0) { addr_ = 6; h_.delay_us(200); }
    rc = en && rc == 0 ? control(0x00, 0x09, 1, 0, 0, nullptr, nullptr) : rc;
    g_tog_in = g_tog_out = g_itog_in = g_itog_out = false;
    check(en && rc == 0 && gz_.st.resets > resets0 && gz_.address() == 6 && gz_.configured(),
          "re-enumerated after replug: bus reset seen, GET_DESCRIPTOR(8), SET_ADDRESS(6), "
          "SET_CONFIGURATION(1): %s", errname(rc));
    rc = control(0x82, 0x00, 0, 0x81, 2, buf, &n);
    check(rc == 0 && n == 2 && buf[0] == 0, "GET_STATUS(ep 0x81) after replug = %02x (halt cleared)", buf[0]);
    check_in_packets(1, g_tog_in, 2, "bulk IN after replug");
}

}  // namespace

void run_selftest(Chip& h, GadgetZero& gz, const GadgetCfg& cfg, int verbose, SelftestResult& res) {
    Host host(h, gz, cfg, verbose, res);
    host.run();
}
