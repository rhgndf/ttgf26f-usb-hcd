// sim.cpp - Verilator model wrapper, scheduler, actors and chip port.
// SPDX-License-Identifier: Apache-2.0
#include "sim.h"
#include "transport.h"

#include <cstdarg>
#include <ctime>
#include "verilated.h"
#if VM_TRACE
#if VM_TRACE_FST
#include "verilated_fst_c.h"
#else
#include "verilated_vcd_c.h"
#endif
#endif

std::atomic<bool> g_quit{false};

static double now_s() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

// ------------------------------------------------------------------ Actor
static Actor* g_starting = nullptr;

Actor::Actor(Sim& sim, std::string name, std::function<void()> body, size_t stack)
    : sim_(sim), name_(std::move(name)), body_(std::move(body)), stack_(stack) {
    getcontext(&ctx_);
    ctx_.uc_stack.ss_sp = stack_.data();
    ctx_.uc_stack.ss_size = stack_.size();
    ctx_.uc_link = &sim_.sched_ctx_;
    makecontext(&ctx_, &Actor::trampoline, 0);
}

void Actor::trampoline() {
    Actor* a = g_starting;
    a->body_();
    a->wk_ = W_DONE;   // returning switches to uc_link (the scheduler)
}

void Actor::block() { swapcontext(&ctx_, &sim_.sched_ctx_); }

// ------------------------------------------------------------------ Sim
Sim::Sim(const SimOptions& o) : opt(o) {
    t0_ = last_stats_wall_ = now_s();
    ctx_ = new VerilatedContext;
    top = new Vcosim_top{ctx_};
#if VM_TRACE
    if (!opt.trace.empty()) {
        ctx_->traceEverOn(true);
        tfp_ = new TraceFile;
        top->trace(tfp_, 99);
        tfp_->open(opt.trace.c_str());
    }
#else
    if (!opt.trace.empty())
        fprintf(stderr, "cosim: --trace ignored: built without tracing (use `make trace`)\n");
#endif
    next_stats_ = opt.stats_cycles;
}

void Sim::finish() {
#if VM_TRACE
    if (tfp_) { tfp_->close(); delete tfp_; tfp_ = nullptr; }
#endif
    if (!finished_) top->final();
    finished_ = true;
}

Sim::~Sim() {
    finish();
    delete top;
    delete ctx_;
}

#if VM_TRACE
void Sim::trace_dump(int edge) {
    // 48 MHz: 20833 ps period, falling edge half way
    tfp_->dump(cycle * 20833 + (edge ? 10417 : 0));
}
#endif

void Sim::reset() {
    top->rst_n = 0;
    for (int i = 0; i < 10; i++) tick();
    top->rst_n = 1;
    for (int i = 0; i < 4; i++) tick();
}

double Sim::wall_s() const { return now_s() - t0_; }

void Sim::resume(Actor* a) {
    cur_ = a;
    if (a->wk_ == Actor::W_START) g_starting = a;
    a->wk_ = Actor::W_TIME;   // overwritten by the next wait
    a->until_ = UINT64_MAX;
    swapcontext(&sched_ctx_, &a->ctx_);
    cur_ = nullptr;
}

void Sim::run() {
    stop_ = false;
    while (!stop_) {
        tick();
        for (Actor* a : actors_)
            if (a->ready(cycle)) resume(a);
        if (bridge_) bridge_->poll();
        if ((cycle & 4095) == 0) housekeeping();
    }
}

void Sim::housekeeping() {
    if (g_quit.load(std::memory_order_relaxed)) stop_ = true;
    if (opt.max_cycles && cycle >= opt.max_cycles) { stop_ = true; hit_max_ = true; }
    if (opt.stats_cycles && cycle >= next_stats_) {
        next_stats_ += opt.stats_cycles;
        print_stats("stats");
    }
}

void Sim::print_stats(const char* tag) {
    double w = now_s();
    double dt = w - last_stats_wall_;
    double cps = dt > 0 ? (cycle - last_stats_cycle_) / dt : 0;
    fprintf(stderr, "[%10.3f ms] %s: %.2f Mcycles/s (%.1f ms USB/s), wall %.1f s, contention %u (conflict %u)\n",
            ms(), tag, cps / 1e6, cps / CYC_PER_MS, w - t0_, contention(), conflict());
    if (on_stats) on_stats();
    last_stats_wall_ = w;
    last_stats_cycle_ = cycle;
}

void Sim::log(const char* who, const char* fmt, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    fprintf(stderr, "[%10.3f ms] %s: %s\n", ms(), who, buf);
}

// ------------------------------------------------------------------ Chip
void Chip::xfer(const uint8_t* tx, size_t n, uint8_t* rx) {
    Actor* a = sim.current();
    spi_.start(tx, n);
    a->spi_ = &spi_;
    a->wk_ = Actor::W_SPI;
    a->block();
    if (rx) memcpy(rx, spi_.rx(), n);
}

void Chip::wr_burst(uint8_t reg, const uint8_t* d, size_t n) {
    buf_[0] = reg & 0x7f;
    memcpy(buf_ + 1, d, n);
    xfer(buf_, n + 1);
}

void Chip::rd_burst(uint8_t reg, uint8_t* out, size_t n) {
    buf_[0] = 0x80 | (reg & 0x7f);
    memset(buf_ + 1, 0, n);
    Actor* a = sim.current();
    spi_.start(buf_, n + 1);
    a->spi_ = &spi_;
    a->wk_ = Actor::W_SPI;
    a->block();
    memcpy(out, spi_.rx() + 1, n);   // byte 0 is clocked out during the command
}

bool Chip::wait_int(uint64_t timeout) {
    if (*int_) return true;
    Actor* a = sim.current();
    a->pin_ = int_;
    a->until_ = timeout == UINT64_MAX ? UINT64_MAX : sim.cycle + timeout;
    a->wk_ = Actor::W_INT;
    a->block();
    return *int_;
}

void Chip::delay_cycles(uint64_t n) {
    Actor* a = sim.current();
    a->until_ = sim.cycle + n;
    a->wk_ = Actor::W_TIME;
    a->block();
}
