// gadget.cpp - Gadget Zero firmware for the device instance D.
//
// The chip arms ONE operation at a time (CMD.OP/EP), so the firmware keeps
// the USB state in software and re-arms after every event:
//   * IRQ.DONE: an armed op completed (RESULT/TOKEN/LEN tell what); CMD.OP
//     is back to 0, so the buffers can be touched and SBUF switched freely.
//   * IRQ.NAK: the host asked for something not armed; TOKEN (PID+EP) is the
//     hint for what to arm next (e.g. IN EP1 -> load source packet, TX EP1).
//   * IRQ.LINE with STATUS.SE0_LONG: bus reset.
// Endpoints: 0x81/0x01 bulk and 0x82/0x02 interrupt (bInterval 4), both
// pairs a source (64-byte packets) and a sink.
// Arming policy (want()): an EP0 control stage in progress wins (TX EP0 for
// IN data / status-IN, RX for OUT data / status-OUT); otherwise follow the
// last NAKed token on EP1/EP2 (TX EPn, RX, or STALL EPn when halted);
// otherwise STALL EP0 after a protocol stall, else RX with ANY=1 (SETUP +
// OUT on any endpoint; ANY=0 until configured or while an OUT endpoint is
// halted). SETUPs are accepted by every armed op, so a new control transfer
// always gets in. Interrupt endpoints are periodic: the host retries a NAKed
// interrupt token only every bInterval frames, while bulk NAKs come back
// within the same frame. The firmware remembers when 0x82 / 0x02 were last
// polled (NAKed or served) and, from bInterval - 1.25 ms to bInterval + 2 ms
// after that, holds the interrupt arm against bulk hints (waking on a timer
// at the window edges). Otherwise the bulk stream would re-take the single
// arm before every poll, and a NAK hint is easily lost: TOKEN already names
// the next bulk token when the firmware reads it.
// Vendor request 0x5d: after its status stage, PULLUP off for wValue ms
// (at least 10), then on again as a freshly attached device.
//
// Buffers: buffer 0 serves EP0 and the OUT endpoints; buffer 1 permanently
// holds the 64-byte source packet for both IN endpoints, so an IN only costs
// a CMD write instead of a 64-byte SPI burst per packet (SBUF=1 only while
// TX EP1/EP2 is armed; HBUF stays 0 except while touching buffer 1). A SETUP
// accepted while TX EPn is armed lands in buffer 1; it is read from there and
// the source packet is reloaded before the next IN.
//
// Changing an op that is still armed: write CMD=0 first, then wait 100 us
// (longer than any data/handshake phase of a token accepted just before)
// and check IRQ.DONE, so no in-flight packet is lost or redirected into the
// wrong buffer.
// SPDX-License-Identifier: Apache-2.0
#include "gadget.h"

#include <algorithm>
#include <cstdarg>
#include <string>

static std::vector<uint8_t> str_desc(const char* s) {
    std::vector<uint8_t> d{(uint8_t)(2 + 2 * strlen(s)), 3};
    for (; *s; s++) { d.push_back((uint8_t)*s); d.push_back(0); }
    return d;
}

GadgetZero::GadgetZero(Chip& chip, const GadgetCfg& cfg)
    : c_(chip), cfg_(cfg), vend_buf_(4096, 0) {
    int m = cfg_.ep0_mps;
    if (m != 8 && m != 16 && m != 32 && m != 64) cfg_.ep0_mps = m = 64;
    dev_desc_ = {18, 1, 0x00, 0x02,          // bLength, DEVICE, bcdUSB 2.00
                 0xff, 0x00, 0x00, (uint8_t)m,   // vendor class, bMaxPacketSize0
                 0x25, 0x05, 0xa0, 0xa4,      // VID 0x0525 PID 0xa4a0 (Gadget Zero)
                 0x00, 0x01, 1, 2, 3, 1};     // bcdDevice 1.00, strings, 1 config
    cfg_desc_ = {9, 2, 46, 0, 1, 1, 0, 0xc0, 1,     // 46 bytes, self-powered, 2 mA
                 9, 4, 0, 0, 4, 0xff, 0, 0, 0,      // interface 0 alt 0: vendor, 4 EPs
                 7, 5, 0x81, 2, 64, 0, 0,           // bulk IN 0x81, 64 (source)
                 7, 5, 0x01, 2, 64, 0, 0,           // bulk OUT 0x01, 64 (sink)
                 7, 5, 0x82, 3, 64, 0, INT_INTERVAL,   // interrupt IN 0x82 (source)
                 7, 5, 0x02, 3, 64, 0, INT_INTERVAL};  // interrupt OUT 0x02 (sink)
    strings_ = {{4, 3, 0x09, 0x04},
                str_desc("tt_um_rhgndf_usb_hcd cosim"),
                str_desc("Gadget Zero"),
                str_desc("0123456789.0123456789.0123456789")};
}

void GadgetZero::log(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    c_.sim.log("D", "%s", buf);
}

void GadgetZero::print_stats() const {
    auto u = [](uint64_t v) { return (unsigned long long)v; };
    fprintf(stderr, "  device: %llu resets, %llu SETUPs (%llu done, %llu stalled), bulk IN/OUT %llu/%llu pkts, "
                    "int IN/OUT %llu/%llu pkts, OUT %llu B (%llu dup), %llu NAK irqs, %llu arm switches, "
                    "%llu src loads, %llu replugs, addr %u%s\n",
            u(st.resets), u(st.setups), u(st.ctl_done), u(st.stalls), u(st.in_pkts[1]), u(st.out_pkts[1]),
            u(st.in_pkts[2]), u(st.out_pkts[2]), u(st.out_bytes), u(st.out_dups), u(st.naks),
            u(st.switches), u(st.src_reloads), u(st.replugs), addr_, configured_ ? ", configured" : "");
}

// ------------------------------------------------------------ main loop
void GadgetZero::run() {
    c_.delay_us(cfg_.connect_delay_us);
    c_.wr(R_CTRL, 0x00);
    c_.wr(R_BUF, 0x00);
    c_.wr(R_HBUF, 0x00);
    c_.wr(R_ADDR, 0x00);
    c_.wr(R_CTRL, CTRL_PULLUP);                 // device mode, connect
    c_.wr(R_IRQ, 0x0f);
    c_.wr(R_IRQ_EN, IRQ_DONE | IRQ_LINE | IRQ_NAK);
    if (cfg_.verbose) log("connected (CTRL=0x02), ep0 mps %d, pattern %d", cfg_.ep0_mps, cfg_.pattern);
    reset_state();
    update_arm();
    for (;;) {
        // also wake when an interrupt-poll window opens or closes
        if (c_.wait_int(per_wake())) service();
        else update_arm();
    }
}

void GadgetZero::service() {
    uint8_t r[7];   // IRQ IRQ_EN ADDR CMD RESULT TOKEN LEN
    c_.rd_burst(R_IRQ, r, 7);
    uint8_t irq = r[0] & (IRQ_DONE | IRQ_LINE | IRQ_NAK);
    if (!irq) return;
    st.irqs++;
    // TOKEN/RESULT are already read: clearing DONE unfreezes TOKEN
    c_.wr(R_IRQ, irq);
    uint8_t result = r[4], token = r[5], len = r[6] & 0x7f;
    bool reset = false;
    if (irq & IRQ_LINE) {
        uint8_t s = c_.rd(R_STATUS);
        if (s & ST_SE0_LONG) { bus_reset(); reset = true; }
    }
    if (irq & IRQ_DONE) {
        armed_ = false;   // hardware cleared CMD.OP
        if (!reset) handle_done(result, token, len);
    } else if ((irq & IRQ_NAK) && !reset) {
        handle_nak(token);
    }
    if (replug_ms_) replug();
    update_arm();
}

// Vendor request 0x5d: after its status stage, drop PULLUP for wValue ms,
// then attach again as a fresh device (address 0, unconfigured, halts and
// toggles cleared), to be reset and enumerated by the host again.
void GadgetZero::replug() {
    int ms = replug_ms_;
    replug_ms_ = 0;
    st.replugs++;
    if (cfg_.verbose) log("replug: disconnect %d ms", ms);
    c_.wr(R_CMD, 0);
    armed_ = false;
    c_.wr(R_CTRL, 0x00);              // PULLUP off: the host's pull-downs give SE0
    c_.delay_us(ms * 1000.0);
    c_.wr(R_ADDR, 0);
    reset_state();
    c_.wr(R_IRQ, 0x0f);               // drop what was latched while detached
    c_.wr(R_CTRL, CTRL_PULLUP);
    if (cfg_.verbose) log("reconnect");
}

void GadgetZero::reset_state() {
    addr_ = 0;
    pending_addr_ = -1;
    pending_replug_ms_ = replug_ms_ = 0;
    configured_ = false;
    for (int e = 0; e < NEP; e++) halt_in_[e] = halt_out_[e] = tog_in_[e] = tog_out_[e] = false;
    hint_ = 0;
    per_seen_[0] = per_seen_[1] = 0;
    stage_ = IDLE;
    ctl_gen_++;
}

void GadgetZero::bus_reset() {
    st.resets++;
    if (cfg_.verbose) log("bus reset");
    c_.wr(R_ADDR, 0);
    reset_state();
}

// ------------------------------------------------------------ events
void GadgetZero::handle_done(uint8_t result, uint8_t token, uint8_t len) {
    uint8_t pid = result & 0x0f, ep = token & 0x0f;
    bool d1 = result & 0x80;
    switch (pid) {
    case PID_SETUP:
        on_setup(len);
        break;
    case PID_OUT:
        if (ep == 0) {
            ep0_out(len, d1);
        } else if (ep < NEP) {   // sinks 0x01 / 0x02: count and discard
            if (ep == 2) per_mark(1);   // interrupt poll served
            if (d1 == tog_out_[ep]) {
                tog_out_[ep] = !tog_out_[ep];
                st.out_pkts[ep]++;
                st.out_bytes += len;
                if (cfg_.verbose >= 2) log("OUT EP%u %u bytes DATA%d", ep, len, d1);
            } else {
                st.out_dups++;
                if (cfg_.verbose) log("OUT EP%u retransmission (DATA%d), dropped", ep, d1);
            }
        } else if (cfg_.verbose) {
            log("OUT completed on unexpected EP%u", ep);
        }
        break;
    case PID_IN:
        if (ep == 0) {
            ep0_in_done();
        } else if (ep < NEP) {   // sources 0x81 / 0x82
            if (ep == 2) per_mark(0);
            if (cfg_.verbose >= 2) log("IN EP%u 64 bytes DATA%d sent", ep, tog_in_[ep]);
            tog_in_[ep] = !tog_in_[ep];
            st.in_pkts[ep]++;
        } else if (cfg_.verbose) {
            log("IN completed on unexpected EP%u", ep);
        }
        break;
    default:
        if (cfg_.verbose) log("DONE with unexpected RESULT 0x%02x TOKEN 0x%02x", result, token);
    }
}

void GadgetZero::handle_nak(uint8_t token) {
    st.naks++;
    uint8_t pid = token >> 4, ep = token & 0x0f;
    if (pid != PID_IN && pid != PID_OUT) return;   // SETUP while unarmed: re-armed below
    if (ep == 0 && pid == PID_OUT && stage_ == DATA_IN) {
        // host went to the status stage early (short read)
        if (cfg_.verbose) log("host ended IN data stage early");
        stage_ = STATUS_OUT;
        ctl_gen_++;
    } else if (ep == 0 && pid == PID_IN && stage_ == DATA_OUT) {
        if (cfg_.verbose) log("host ended OUT data stage early");
        finish_out_data();
        stage_ = STATUS_IN;
        ctl_gen_++;
    }
    if (cfg_.verbose >= 2 && token != hint_) log("NAK hint %s EP%u", pid == PID_IN ? "IN" : "OUT", ep);
    hint_ = token;
    if (ep == 2) per_mark(pid == PID_IN ? 0 : 1);
}

// Interrupt endpoints are polled once per bInterval frames, and a NAKed poll
// is retried only bInterval frames later. A NAK hint can be lost when another
// token follows before TOKEN is read (e.g. a bulk IN stream on the armed
// endpoint), so the firmware also remembers when each interrupt endpoint was
// last polled and holds its arm while the next poll is due.
void GadgetZero::per_mark(int dir) {
    per_seen_[dir] = c_.sim.cycle ? c_.sim.cycle : 1;
}

int GadgetZero::per_due() const {
    if (!configured_) return -1;
    int best = -1;
    for (int d = 0; d < 2; d++) {
        uint64_t s = per_seen_[d];
        if (!s || (d == 0 ? halt_in_[2] : halt_out_[2])) continue;
        uint64_t now = c_.sim.cycle;
        if (now < s + PER_OPEN || now >= s + PER_CLOSE) continue;
        if (best < 0 || s < per_seen_[best]) best = d;   // the longer-waiting one
    }
    return best;
}

uint64_t GadgetZero::per_wake() const {
    if (!configured_) return UINT64_MAX;
    uint64_t now = c_.sim.cycle, t = UINT64_MAX;
    for (int d = 0; d < 2; d++) {
        uint64_t s = per_seen_[d];
        if (!s) continue;
        uint64_t e = now < s + PER_OPEN ? s + PER_OPEN : now < s + PER_CLOSE ? s + PER_CLOSE : 0;
        if (e && e - now < t) t = e - now;
    }
    return t;
}

// ------------------------------------------------------------ EP0
void GadgetZero::on_setup(uint8_t len) {
    if (sbuf_ == 1) {
        // TX EP1/EP2 was armed: the SETUP landed in buffer 1 over the source
        // packet. Read LEN + 8 DATA in one burst (address stays at DATA).
        uint8_t b[9];
        c_.wr(R_HBUF, 1);
        c_.rd_burst(R_LEN, b, 9);
        c_.wr(R_HBUF, 0);
        len = b[0] & 0x7f;
        memcpy(setup_, b + 1, 8);
        src_loaded_ = false;
    } else {
        c_.rd_burst(R_DATA, setup_, 8);
    }
    st.setups++;
    stage_ = IDLE;
    pending_addr_ = -1;
    pending_replug_ms_ = 0;
    ctl_gen_++;
    const uint8_t* s = setup_;
    uint16_t wv = s[2] | (s[3] << 8), wi = s[4] | (s[5] << 8), wl = s[6] | (s[7] << 8);
    if (cfg_.verbose)
        log("SETUP %02x %02x wValue %04x wIndex %04x wLength %u", s[0], s[1], wv, wi, wl);
    if (len != 8) { stall_ep0("SETUP length != 8"); return; }

    std::vector<uint8_t> resp;
    int type = (s[0] >> 5) & 3;
    bool ok = type == 0 ? std_request(s, resp) : type == 2 ? vendor_request(s, resp) : false;
    if (!ok) { stall_ep0("unsupported request"); return; }
    if (s[0] & 0x80) {
        if (wl == 0) {
            stage_ = STATUS_IN;   // no data stage: status is IN (ZLP)
        } else {
            if (resp.size() > wl) resp.resize(wl);
            ctl_in_ = resp;
            ctl_off_ = 0;
            ctl_zlp_ = resp.size() < wl && resp.size() % cfg_.ep0_mps == 0;
            ctl_tog_ = true;
            stage_ = DATA_IN;
        }
    } else if (wl == 0) {
        stage_ = STATUS_IN;
    } else {
        ctl_out_.clear();
        ctl_out_len_ = wl;
        ctl_tog_ = true;
        stage_ = DATA_OUT;
    }
}

void GadgetZero::stall_ep0(const char* why) {
    st.stalls++;
    if (cfg_.verbose) log("STALL EP0 (%s)", why);
    stage_ = STALLED;
    ctl_gen_++;
}

bool GadgetZero::get_descriptor(uint16_t wv, std::vector<uint8_t>& resp) {
    uint8_t type = wv >> 8, idx = wv & 0xff;
    switch (type) {
    case 1: if (idx) return false; resp = dev_desc_; return true;
    case 2: if (idx) return false; resp = cfg_desc_; return true;
    case 3: if (idx >= strings_.size()) return false; resp = strings_[idx]; return true;
    default: return false;   // DEVICE_QUALIFIER, OTHER_SPEED_CONFIG, BOS...: full speed only
    }
}

bool GadgetZero::std_request(const uint8_t* s, std::vector<uint8_t>& resp) {
    uint8_t rt = s[0], req = s[1], rcpt = rt & 0x1f;
    bool in = rt & 0x80;
    uint16_t wv = s[2] | (s[3] << 8), wi = s[4] | (s[5] << 8), wl = s[6] | (s[7] << 8);
    switch (req) {
    case 0x00:   // GET_STATUS
        if (!in || wv != 0 || wl == 0) return false;
        if (rcpt == 0) { resp = {0x01, 0x00}; return true; }   // self-powered
        if (rcpt == 1) { if (!configured_ || wi != 0) return false; resp = {0, 0}; return true; }
        if (rcpt == 2) {
            uint8_t ep = wi & 0xff;
            if ((ep & 0x7f) == 0) { resp = {0, 0}; return true; }
            if (configured_ && ep_valid(ep)) {
                bool h = (ep & 0x80) ? halt_in_[ep & 0x0f] : halt_out_[ep & 0x0f];
                resp = {(uint8_t)h, 0};
                return true;
            }
        }
        return false;
    case 0x01:   // CLEAR_FEATURE
    case 0x03: { // SET_FEATURE
        bool set = req == 0x03;
        if (in || wl) return false;
        if (rcpt == 0) return !set && wv == 1;   // clear DEVICE_REMOTE_WAKEUP: no-op
        if (rcpt != 2 || wv != 0) return false;  // only ENDPOINT_HALT
        uint8_t ep = wi & 0xff;
        if ((ep & 0x7f) == 0) return !set;
        if (!configured_) return false;
        if (!ep_valid(ep)) return false;
        int n = ep & 0x0f;   // clearing (even when not halted) resets the toggle
        if (ep & 0x80) { halt_in_[n] = set; if (!set) tog_in_[n] = false; }
        else { halt_out_[n] = set; if (!set) tog_out_[n] = false; }
        if (cfg_.verbose) log("%s_FEATURE(ENDPOINT_HALT) ep 0x%02x", set ? "SET" : "CLEAR", ep);
        return true;
    }
    case 0x05:   // SET_ADDRESS: applied after the status stage
        if (in || rcpt || wv > 127 || wi || wl) return false;
        pending_addr_ = wv;
        return true;
    case 0x06:   // GET_DESCRIPTOR
        if (!in || rcpt) return false;
        return get_descriptor(wv, resp);
    case 0x08:   // GET_CONFIGURATION
        if (!in || rcpt || wl == 0) return false;
        resp = {(uint8_t)(configured_ ? 1 : 0)};
        return true;
    case 0x09:   // SET_CONFIGURATION
        if (in || rcpt || wl || wv > 1) return false;
        configured_ = wv == 1;
        for (int e = 0; e < NEP; e++) halt_in_[e] = halt_out_[e] = tog_in_[e] = tog_out_[e] = false;
        per_seen_[0] = per_seen_[1] = 0;
        if (cfg_.verbose) log("SET_CONFIGURATION(%u)", wv);
        return true;
    case 0x0a:   // GET_INTERFACE
        if (!in || rcpt != 1 || !configured_ || wi != 0 || wl == 0) return false;
        resp = {0};
        return true;
    case 0x0b:   // SET_INTERFACE(0, 0): resets toggles and halts
        if (in || rcpt != 1 || !configured_ || wi != 0 || wv != 0 || wl) return false;
        for (int e = 0; e < NEP; e++) halt_in_[e] = halt_out_[e] = tog_in_[e] = tog_out_[e] = false;
        return true;
    default:
        return false;
    }
}

bool GadgetZero::vendor_request(const uint8_t* s, std::vector<uint8_t>& resp) {
    uint16_t wv = s[2] | (s[3] << 8), wi = s[4] | (s[5] << 8), wl = s[6] | (s[7] << 8);
    if (s[1] == 0x5d && s[0] == 0x40) {              // replug after the status stage
        if (wi || wl) return false;
        pending_replug_ms_ = std::max<int>(wv, REPLUG_MIN_MS);
        return true;
    }
    if (wv || wi || wl > vend_buf_.size()) return false;
    if (s[1] == 0x5b && s[0] == 0x40) return true;   // control OUT: data stage fills vend_buf_
    if (s[1] == 0x5c && s[0] == 0xc0) {              // control IN: return the buffer
        resp.assign(vend_buf_.begin(), vend_buf_.begin() + wl);
        return true;
    }
    return false;
}

void GadgetZero::finish_out_data() {
    if (setup_[1] == 0x5b && setup_[0] == 0x40) {
        std::copy(ctl_out_.begin(), ctl_out_.end(), vend_buf_.begin());
        if (cfg_.verbose) log("vendor 0x5b stored %zu bytes", ctl_out_.size());
    }
}

void GadgetZero::ep0_out(uint8_t len, bool d1) {
    if (stage_ == DATA_OUT) {
        if (d1 != ctl_tog_) { st.out_dups++; return; }   // retransmission
        ctl_tog_ = !ctl_tog_;
        uint8_t tmp[64];
        size_t n = std::min<size_t>(len, 64);
        if (n) c_.rd_burst(R_DATA, tmp, n);
        size_t take = std::min(n, ctl_out_len_ - ctl_out_.size());
        ctl_out_.insert(ctl_out_.end(), tmp, tmp + take);
        if (ctl_out_.size() >= ctl_out_len_ || len < cfg_.ep0_mps) {
            finish_out_data();
            stage_ = STATUS_IN;
            ctl_gen_++;
        }
    } else if (stage_ == STATUS_OUT || stage_ == DATA_IN) {
        // status stage of a control read (zero-length OUT)
        if (len && cfg_.verbose) log("status OUT carried %u bytes", len);
        st.ctl_done++;
        if (cfg_.verbose) log("control read done (%zu bytes)", ctl_in_.size());
        stage_ = IDLE;
        ctl_gen_++;
    } else if (cfg_.verbose) {
        log("unexpected OUT EP0 (%u bytes) in stage %d", len, stage_);
    }
}

void GadgetZero::ep0_in_done() {
    if (stage_ == DATA_IN) {
        ctl_off_ += cur_chunk_;
        ctl_tog_ = !ctl_tog_;
        if (cur_chunk_ < cfg_.ep0_mps) ctl_zlp_ = false;   // short packet / ZLP sent
        if (ctl_off_ >= ctl_in_.size() && !ctl_zlp_) stage_ = STATUS_OUT;
        ctl_gen_++;
    } else if (stage_ == STATUS_IN) {
        if (pending_addr_ >= 0) {
            c_.wr(R_ADDR, (uint8_t)pending_addr_);
            addr_ = (uint8_t)pending_addr_;
            pending_addr_ = -1;
            if (cfg_.verbose) log("address %u", addr_);
        }
        replug_ms_ = pending_replug_ms_;
        pending_replug_ms_ = 0;
        st.ctl_done++;
        if (cfg_.verbose) log("control write done");
        stage_ = IDLE;
        ctl_gen_++;
    } else if (cfg_.verbose) {
        log("unexpected IN EP0 completion in stage %d", stage_);
    }
}

// ------------------------------------------------------------ arming
bool GadgetZero::ep_valid(uint8_t a) const {
    return a == 0x81 || a == 0x01 || a == 0x82 || a == 0x02;
}

// RX for OUT endpoint `ep` (0 = just EP0): ANY=1 takes every OUT endpoint,
// unless one is halted (its OUTs must STALL, not be ACKed): then only `ep`.
GadgetZero::Arm GadgetZero::rx_arm(int ep) const {
    Arm a;
    a.kind = Arm::RX;
    bool any_halted = false;
    for (int e = 1; e < NEP; e++) any_halted |= halt_out_[e];
    a.flag = configured_ && !any_halted;
    a.ep = a.flag ? 0 : (uint8_t)ep;
    return a;
}

GadgetZero::Arm GadgetZero::want() const {
    Arm a;
    switch (stage_) {
    case DATA_IN:
        a.kind = Arm::TX0; a.flag = ctl_tog_; a.tag = ctl_gen_; return a;
    case STATUS_IN:
        a.kind = Arm::TX0; a.flag = true; a.tag = ctl_gen_; return a;
    case DATA_OUT:
    case STATUS_OUT:
        return rx_arm(0);
    default:
        break;
    }
    // an interrupt poll that is due is held and beats bulk hints; otherwise
    // follow the last NAKed token
    uint8_t h = hint_;
    int due = per_due();
    if (due >= 0) h = (uint8_t)((due == 0 ? PID_IN : PID_OUT) << 4 | 2);
    uint8_t pid = h >> 4, ep = h & 0x0f;
    if (configured_ && ep >= 1 && ep < NEP) {
        if (pid == PID_IN) {
            if (halt_in_[ep]) { a.kind = Arm::STALL; a.ep = ep; }
            else { a.kind = Arm::TXEP; a.ep = ep; a.flag = tog_in_[ep]; }
            return a;
        }
        if (pid == PID_OUT) {
            if (halt_out_[ep]) { a.kind = Arm::STALL; a.ep = ep; return a; }
            return rx_arm(ep);
        }
    }
    if (stage_ == STALLED) {
        a.kind = Arm::STALL;   // EP0
        return a;
    }
    return rx_arm(0);
}

std::string GadgetZero::arm_name(const Arm& a) const {
    char b[48];
    switch (a.kind) {
    case Arm::RX:    snprintf(b, sizeof b, a.flag ? "RX ANY" : "RX EP%u", a.ep); break;
    case Arm::TX0:   snprintf(b, sizeof b, "TX EP0"); break;
    case Arm::TXEP:  snprintf(b, sizeof b, "TX EP%u", a.ep); break;
    case Arm::STALL: snprintf(b, sizeof b, "STALL EP%u", a.ep); break;
    default:         snprintf(b, sizeof b, "none"); break;
    }
    return b;
}

void GadgetZero::update_arm() {
    Arm w = want();
    if (armed_ && w == cur_) return;
    if (armed_) {
        // a token accepted just before CMD=0 may still have its data or
        // handshake phase on the wire (<= ~60 us): let it complete
        st.switches++;
        if (cfg_.verbose) log("re-arm %s -> %s", arm_name(cur_).c_str(), arm_name(w).c_str());
        c_.wr(R_CMD, 0);
        armed_ = false;
        c_.delay_us(100);
        if (c_.rd(R_IRQ) & IRQ_DONE) return;   // serviced next, then re-decided
    }
    arm(w);
}

void GadgetZero::load_source() {
    uint8_t b[65];
    b[0] = 64;   // LEN (resets the pointer), then 64 x DATA
    for (int i = 0; i < 64; i++) b[1 + i] = cfg_.pattern == 1 ? (uint8_t)(i % 63) : 0;
    c_.wr(R_HBUF, 1);
    c_.wr_burst(R_LEN, b, sizeof b);
    c_.wr(R_HBUF, 0);
    src_loaded_ = true;
    st.src_reloads++;
}

void GadgetZero::arm(const Arm& w) {
    uint8_t cmd = 0;
    int need_sbuf = 0;
    switch (w.kind) {
    case Arm::RX:
        cmd = mk_cmd(OP_OUT_RX, w.ep, false, w.flag);
        break;
    case Arm::TX0: {
        uint8_t b[65];
        size_t n = 0;
        if (stage_ == DATA_IN)
            n = std::min<size_t>(cfg_.ep0_mps, ctl_in_.size() - ctl_off_);
        b[0] = (uint8_t)n;
        if (n) memcpy(b + 1, &ctl_in_[ctl_off_], n);
        c_.wr_burst(R_LEN, b, 1 + n);
        cur_chunk_ = (uint8_t)n;
        cmd = mk_cmd(OP_IN_TX, 0, w.flag);
        break;
    }
    case Arm::TXEP:   // both sources send the resident packet in buffer 1
        if (!src_loaded_) load_source();
        need_sbuf = 1;
        cmd = mk_cmd(OP_IN_TX, w.ep, w.flag);
        break;
    case Arm::STALL:
        cmd = mk_cmd(OP_STALL, w.ep);
        break;
    default:
        return;
    }
    if (sbuf_ != need_sbuf) {   // safe: nothing is armed here
        c_.wr(R_BUF, (uint8_t)(need_sbuf << 1));
        sbuf_ = need_sbuf;
    }
    c_.wr(R_CMD, cmd);
    armed_ = true;
    cur_ = w;
    if (cfg_.verbose >= 2) {
        if (w.kind == Arm::TX0) log("arm TX EP0 %u bytes DATA%d (CMD=0x%02x)", cur_chunk_, w.flag, cmd);
        else log("arm %s%s (CMD=0x%02x)", arm_name(w).c_str(),
                 w.kind == Arm::TXEP ? (w.flag ? " DATA1" : " DATA0") : "", cmd);
    }
}
