// sim.h - Verilator co-simulation core: clock tick, SPI master engines,
// cooperative actors (blocking C++ firmware on ucontext coroutines) and a
// blocking register-port API for the chip.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
#include <ucontext.h>

#include "Vcosim_top.h"

class VerilatedContext;
#if VM_TRACE
#if VM_TRACE_FST
class VerilatedFstC;
using TraceFile = VerilatedFstC;
#else
class VerilatedVcdC;
using TraceFile = VerilatedVcdC;
#endif
#endif

// ---------------------------------------------------------------- constants
constexpr uint64_t CYC_PER_US = 48;          // 48 MHz system clock
constexpr uint64_t CYC_PER_MS = 48000;

// register map (docs/info.md)
enum : uint8_t {
    R_ID = 0x0, R_CTRL = 0x1, R_STATUS = 0x2, R_IRQ = 0x3, R_IRQ_EN = 0x4,
    R_ADDR = 0x5, R_CMD = 0x6, R_RESULT = 0x7, R_TOKEN = 0x8, R_LEN = 0x9,
    R_DATA = 0xA, R_FRAME_L = 0xB, R_FRAME_H = 0xC, R_BUF = 0xD, R_HBUF = 0xE,
};
enum : uint8_t {   // CTRL
    CTRL_HOST = 0x01, CTRL_PULLUP = 0x02, CTRL_SOF_EN = 0x04,
    CTRL_FORCE_SE0 = 0x08, CTRL_FORCE_K = 0x10, CTRL_VBUS_EN = 0x20,
};
enum : uint8_t {   // STATUS
    ST_DM = 0x01, ST_DP = 0x02, ST_SE0_LONG = 0x04, ST_BUSY = 0x08, ST_VBUS = 0x10,
};
enum : uint8_t {   // IRQ / IRQ_EN
    IRQ_DONE = 0x01, IRQ_SOF = 0x02, IRQ_LINE = 0x04, IRQ_NAK = 0x08,
};
enum : uint8_t {   // CMD.OP (<<4)
    OP_SETUP_IDLE = 0, OP_OUT_RX = 1, OP_IN_TX = 2, OP_STALL = 3,
};
enum : uint8_t {   // PIDs
    PID_OUT = 0x1, PID_IN = 0x9, PID_SOF = 0x5, PID_SETUP = 0xD,
    PID_DATA0 = 0x3, PID_DATA1 = 0xB, PID_ACK = 0x2, PID_NAK = 0xA, PID_STALL = 0xE,
};
inline uint8_t mk_cmd(int op, int ep, bool data1 = false, bool any = false) {
    return (uint8_t)((any ? 0x80 : 0) | (data1 ? 0x40 : 0) | ((op & 3) << 4) | (ep & 15));
}

// ----------------------------------------------------------- SPI master
// SPI mode 0, MSB first, SCK = clk/12 (6 clocks low with COPI set, 6 high,
// CIPO sampled at the end of the high phase), CS_N framed around the whole
// transaction. step() is called once per clock right after the rising edge
// and computes the pin levels for the next clock.
class SpiMaster {
public:
    static constexpr int HALF = 6, CS_SETUP = 10, CS_HOLD = 10, CS_GAP = 10;
    static constexpr size_t MAXLEN = 4096 + 64;

    uint8_t sck = 0, copi = 0, cs_n = 1;
    uint64_t xfers = 0, bytes = 0;

    bool busy() const { return ph_ != IDLE; }
    void start(const uint8_t* tx, size_t n) {
        if (n > MAXLEN) n = MAXLEN;
        memcpy(tx_, tx, n);
        n_ = n; idx_ = 0; bit_ = 0; acc_ = 0;
        cs_n = 0; sck = 0; copi = 0;
        ph_ = SETUP; cnt_ = CS_SETUP;
        xfers++; bytes += n;
    }
    const uint8_t* rx() const { return rx_; }
    size_t len() const { return n_; }

    inline void step(uint8_t cipo) {
        if (ph_ == IDLE || --cnt_ > 0) return;
        switch (ph_) {
        case SETUP:
            if (n_ == 0) { ph_ = HOLD; cnt_ = CS_HOLD; } else load_bit();
            break;
        case LOW:
            sck = 1; ph_ = HIGH; cnt_ = HALF;
            break;
        case HIGH:
            acc_ = (uint8_t)((acc_ << 1) | (cipo & 1));
            sck = 0;
            if (++bit_ == 8) {
                rx_[idx_++] = acc_; acc_ = 0; bit_ = 0;
                if (idx_ == n_) { copi = 0; ph_ = HOLD; cnt_ = CS_HOLD; break; }
            }
            load_bit();
            break;
        case HOLD:
            cs_n = 1; ph_ = GAP; cnt_ = CS_GAP;
            break;
        case GAP:
            ph_ = IDLE;
            break;
        default: break;
        }
    }

private:
    enum Phase : uint8_t { IDLE, SETUP, LOW, HIGH, HOLD, GAP };
    void load_bit() { copi = (tx_[idx_] >> (7 - bit_)) & 1; ph_ = LOW; cnt_ = HALF; }
    Phase ph_ = IDLE;
    int cnt_ = 0, bit_ = 0;
    size_t n_ = 0, idx_ = 0;
    uint8_t acc_ = 0;
    uint8_t tx_[MAXLEN], rx_[MAXLEN];
};

// ----------------------------------------------------------- actors
// An actor is a piece of ordinary blocking C++ (device firmware, selftest
// host) running on its own ucontext stack. When it waits (SPI transfer,
// delay, INT pin) it switches back to the scheduler, which runs tick() and
// resumes it as soon as the wait condition holds. Conditions are checked
// every clock without a context switch.
class Sim;
class Actor {
public:
    enum Wait : uint8_t { W_START, W_SPI, W_TIME, W_INT, W_DONE };
    Actor(Sim& sim, std::string name, std::function<void()> body, size_t stack = 1 << 20);
    inline bool ready(uint64_t cyc) const {
        switch (wk_) {
        case W_START: return true;
        case W_SPI:   return !spi_->busy();
        case W_TIME:  return cyc >= until_;
        case W_INT:   return *pin_ || cyc >= until_;
        default:      return false;
        }
    }
    bool finished() const { return wk_ == W_DONE; }
    const std::string& name() const { return name_; }

private:
    friend class Sim;
    friend class Chip;
    static void trampoline();
    void block();   // switch back to the scheduler
    Sim& sim_;
    std::string name_;
    std::function<void()> body_;
    std::vector<char> stack_;
    ucontext_t ctx_;
    Wait wk_ = W_START;
    uint64_t until_ = 0;
    const SpiMaster* spi_ = nullptr;
    const uint8_t* pin_ = nullptr;
};

// ----------------------------------------------------------- simulator
class HostBridge;
struct SimOptions {
    int verbose = 0;
    uint64_t max_cycles = 0;          // 0 = unlimited
    uint64_t stats_cycles = 0;        // periodic stats interval (0 = off)
    std::string trace;                // .fst/.vcd path (trace build only)
};

class Sim {
public:
    explicit Sim(const SimOptions& o);
    ~Sim();

    Vcosim_top* top = nullptr;
    SpiMaster hspi, dspi;             // H (host) and D (device) SPI masters
    uint64_t cycle = 0;
    const SimOptions opt;

    void reset();
    void finish();   // flush/close the trace and finalize the model
    // one 48 MHz clock: apply SPI pins, rising edge, advance SPI engines,
    // falling edge
    inline void tick() {
        top->h_sck = hspi.sck; top->h_copi = hspi.copi; top->h_cs_n = hspi.cs_n;
        top->d_sck = dspi.sck; top->d_copi = dspi.copi; top->d_cs_n = dspi.cs_n;
        top->clk = 1;
        top->eval();
#if VM_TRACE
        if (tfp_) trace_dump(0);
#endif
        hspi.step(top->h_cipo);
        dspi.step(top->d_cipo);
        if (top->h_int != h_int_prev_) {
            h_int_prev_ = top->h_int;
            if (h_int_prev_ && on_h_int_rise) on_h_int_rise();
        }
        top->clk = 0;
        top->eval();
#if VM_TRACE
        if (tfp_) trace_dump(1);
#endif
        ++cycle;
    }

    void add_actor(Actor* a) { actors_.push_back(a); }
    void set_bridge(HostBridge* b) { bridge_ = b; }
    // scheduler: tick, resume ready actors, poll the bridge; returns when
    // stop() is called, max_cycles is reached or a quit was requested
    void run();
    void stop() { stop_ = true; }
    bool hit_max() const { return hit_max_; }
    Actor* current() const { return cur_; }

    std::function<void()> on_h_int_rise;   // H INT pin 0->1 (bridge events)
    std::function<void()> on_stats;        // extra lines for periodic stats

    double ms() const { return (double)cycle / CYC_PER_MS; }
    uint32_t contention() const { return top->contention; }
    uint32_t conflict() const { return top->conflict; }
    double wall_s() const;                 // wall time since construction
    void print_stats(const char* tag);
    void log(const char* who, const char* fmt, ...) __attribute__((format(printf, 3, 4)));

private:
    friend class Actor;
    void resume(Actor* a);
    void housekeeping();
#if VM_TRACE
    void trace_dump(int edge);
    TraceFile* tfp_ = nullptr;
#endif
    VerilatedContext* ctx_ = nullptr;
    std::vector<Actor*> actors_;
    HostBridge* bridge_ = nullptr;
    ucontext_t sched_ctx_;
    Actor* cur_ = nullptr;
    bool stop_ = false, hit_max_ = false, finished_ = false;
    uint8_t h_int_prev_ = 0;
    uint64_t next_stats_ = 0, last_stats_cycle_ = 0;
    double last_stats_wall_ = 0, t0_ = 0;
};

extern std::atomic<bool> g_quit;   // set by signals / transport errors

// ----------------------------------------------------------- chip port
// Blocking register access to one instance through its SPI master. Must be
// called from inside an actor: each call starts an SPI transaction and
// blocks (the scheduler keeps ticking the whole simulation) until it ends.
class Chip {
public:
    Chip(Sim& sim, SpiMaster& spi, const uint8_t* int_pin, const char* name)
        : sim(sim), spi_(spi), int_(int_pin), name_(name) {}
    Sim& sim;

    void xfer(const uint8_t* tx, size_t n, uint8_t* rx = nullptr);
    void wr(uint8_t reg, uint8_t v) { uint8_t b[2] = {(uint8_t)(reg & 0x7f), v}; xfer(b, 2); }
    void wr_burst(uint8_t reg, const uint8_t* d, size_t n);   // auto-increment (stays at DATA)
    uint8_t rd(uint8_t reg) { uint8_t v; rd_burst(reg, &v, 1); return v; }
    void rd_burst(uint8_t reg, uint8_t* out, size_t n);
    bool int_pin() const { return *int_; }
    // wait until INT is high or `timeout` clocks passed; true if INT high
    bool wait_int(uint64_t timeout = UINT64_MAX);
    void delay_cycles(uint64_t n);
    void delay_us(double us) { delay_cycles((uint64_t)(us * CYC_PER_US)); }
    const char* name() const { return name_; }

private:
    SpiMaster& spi_;
    const uint8_t* int_;
    const char* name_;
    uint8_t buf_[SpiMaster::MAXLEN];
};
