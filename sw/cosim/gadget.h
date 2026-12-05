// gadget.h - Gadget-Zero-compatible full-speed device firmware for instance D
// (VID 0x0525 PID 0xa4a0, vendor interface: bulk source 0x81 / sink 0x01,
// interrupt source 0x82 / sink 0x02), written as blocking C++ on top of Chip
// register accesses.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "sim.h"

#ifndef GZ_EP0_MPS
#define GZ_EP0_MPS 64       // bMaxPacketSize0; 8 also works (or --ep0-mps 8)
#endif

struct GadgetCfg {
    int ep0_mps = GZ_EP0_MPS;
    int pattern = 0;              // IN data (0x81, 0x82): 0 = zeros, 1 = (i % 64) % 63
    int verbose = 0;
    double connect_delay_us = 100;
};

class GadgetZero {
public:
    GadgetZero(Chip& chip, const GadgetCfg& cfg);
    void run();   // firmware main loop, never returns

    struct Stats {
        uint64_t resets = 0, setups = 0, stalls = 0, ctl_done = 0;
        uint64_t in_pkts[3] = {}, out_pkts[3] = {};   // per endpoint number 1 (bulk), 2 (interrupt)
        uint64_t out_bytes = 0, out_dups = 0;
        uint64_t naks = 0, switches = 0, src_reloads = 0, irqs = 0, replugs = 0;
    } st;
    bool configured() const { return configured_; }
    uint8_t address() const { return addr_; }
    void print_stats() const;

private:
    // What is armed in CMD (hardware holds only one operation at a time)
    struct Arm {
        enum Kind : uint8_t { NONE, RX, TX0, TXEP, STALL } kind = NONE;
        uint8_t ep = 0;        // CMD.EP (RX: 0 with ANY, or the one OUT EP)
        bool flag = false;     // RX: CMD.ANY; TX: CMD.DATA1
        uint32_t tag = 0;      // TX0: generation of the EP0 chunk
        bool operator==(const Arm& o) const {
            return kind == o.kind && ep == o.ep && flag == o.flag && tag == o.tag;
        }
    };
    static constexpr int NEP = 3;                 // endpoint numbers 0..2
    static constexpr int REPLUG_MIN_MS = 10;      // floor for vendor request 0x5d
    static constexpr int INT_INTERVAL = 4;        // bInterval of 0x82 / 0x02 (frames)
    // window in which the next poll of an interrupt endpoint is expected,
    // relative to its last poll: the host retries bInterval frames later
    static constexpr uint64_t PER_OPEN = INT_INTERVAL * CYC_PER_MS - 5 * CYC_PER_MS / 4;
    static constexpr uint64_t PER_CLOSE = (INT_INTERVAL + 2) * CYC_PER_MS;
    enum Stage : uint8_t { IDLE, DATA_IN, DATA_OUT, STATUS_IN, STATUS_OUT, STALLED };

    void service();
    void bus_reset();
    void reset_state();
    void handle_done(uint8_t result, uint8_t token, uint8_t len);
    void handle_nak(uint8_t token);
    void replug();
    void on_setup(uint8_t len);
    bool std_request(const uint8_t* s, std::vector<uint8_t>& resp);
    bool vendor_request(const uint8_t* s, std::vector<uint8_t>& resp);
    bool get_descriptor(uint16_t wv, std::vector<uint8_t>& resp);
    void stall_ep0(const char* why);
    void ep0_out(uint8_t len, bool d1);
    void ep0_in_done();
    void finish_out_data();
    Arm want() const;
    int per_due() const;                  // interrupt poll expected now: 0 IN, 1 OUT, -1
    uint64_t per_wake() const;            // cycles to the next window edge
    void per_mark(int dir);
    Arm rx_arm(int ep) const;
    bool ep_valid(uint8_t addr) const;    // 0x81 0x01 0x82 0x02
    void update_arm();
    void arm(const Arm& w);
    void load_source();
    std::string arm_name(const Arm& a) const;
    void log(const char* fmt, ...) __attribute__((format(printf, 2, 3)));

    Chip& c_;
    GadgetCfg cfg_;
    std::vector<uint8_t> dev_desc_, cfg_desc_;
    std::vector<std::vector<uint8_t>> strings_;

    // USB device state
    uint8_t addr_ = 0;
    int pending_addr_ = -1;
    int pending_replug_ms_ = 0;                 // 0x5d accepted, after its status stage
    int replug_ms_ = 0;                         // status stage done: disconnect now
    bool configured_ = false;
    bool halt_in_[NEP] = {}, halt_out_[NEP] = {};   // [1]: 0x81/0x01, [2]: 0x82/0x02
    bool tog_in_[NEP] = {}, tog_out_[NEP] = {};     // next DATA1?
    uint8_t hint_ = 0;                          // last NAKed IN/OUT token
    uint64_t per_seen_[2] = {};                 // cycle of the last poll of 0x82 [0] /
                                                // 0x02 [1] (NAKed or served), 0: none

    // EP0 control transfer
    Stage stage_ = IDLE;
    uint8_t setup_[8] = {};
    std::vector<uint8_t> ctl_in_, ctl_out_;
    size_t ctl_off_ = 0, ctl_out_len_ = 0;
    bool ctl_zlp_ = false, ctl_tog_ = true;
    uint32_t ctl_gen_ = 1;
    uint8_t cur_chunk_ = 0;
    std::vector<uint8_t> vend_buf_;             // 0x5b / 0x5c buffer (4096)

    // hardware state mirror
    bool armed_ = false;
    Arm cur_;
    int sbuf_ = 0;                              // BUF.SBUF; HBUF is kept 0 at rest
    bool src_loaded_ = false;                   // buffer 1 holds the source packet
};
