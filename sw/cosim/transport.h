// transport.h - SPI frame protocol between the Linux side and instance H.
//
// Request  (Linux -> sim): u32 len; u32 seq; u8 tx[len]     (len <= 4096)
//   = one complete SPI message: CS_N low, shift len bytes, CS_N high.
// Response (sim -> Linux): u32 type; u32 seq; ...
//   type 0: SPI response, followed by exactly len CIPO bytes (seq echoed)
//   type 1: interrupt event (H's INT pin went 0->1), no payload, seq = 0
// All fields little-endian. At most one request is outstanding.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <cstdint>
#include <string>

#include "sim.h"

constexpr uint32_t FRAME_MAX = 4096;
constexpr uint32_t FT_SPI = 0, FT_IRQ = 1;

inline uint32_t get_le32(const uint8_t* p) {
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline void put_le32(uint8_t* p, uint32_t v) {
    p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

// fd helpers (EINTR-safe); return false on EOF/error
bool write_all(int fd, const void* buf, size_t n);
bool read_full(int fd, void* buf, size_t n);
// open a stream: "unix:PATH" listens and accepts one connection; anything
// else is opened read/write and, if a tty, put in raw mode (baud 0 = keep)
int open_stream(const std::string& spec, int baud);
int open_uctl(const std::string& path);

// single-slot request handoff from a reader thread to the sim loop
struct Mailbox {
    std::atomic<int> full{0};
    uint32_t seq = 0, len = 0;
    uint8_t data[FRAME_MAX];
    // reader side: wait for the slot (normally already free), fill, publish
    bool put(uint32_t seq, const uint8_t* d, uint32_t len);
};

// reader threads: block in read(), hand each request frame to the mailbox
void start_uctl_reader(int fd, Mailbox* mb, int verbose);
void start_stream_reader(int fd, Mailbox* mb, int verbose);

// Runs H's SPI master on behalf of the Linux side; lives in the sim loop.
class HostBridge {
public:
    HostBridge(Sim& sim, int out_fd, bool uctl, int verbose)
        : sim_(sim), fd_(out_fd), uctl_(uctl), verbose_(verbose) {}
    Mailbox mb;
    uint64_t frames = 0, events = 0, bytes = 0;

    inline void poll() {   // called every clock: no syscalls here
        if (inflight_) {
            if (!sim_.hspi.busy()) complete();
        } else if (mb.full.load(std::memory_order_acquire)) {
            sim_.hspi.start(mb.data, mb.len);
            inflight_ = true;
        }
    }
    void int_rise();       // H INT 0->1: send a type-1 frame

private:
    void complete();
    void send(const uint8_t* buf, size_t n);
    Sim& sim_;
    int fd_;
    bool uctl_;
    int verbose_;
    bool inflight_ = false;
    uint8_t out_[8 + SpiMaster::MAXLEN];
};

// --relay: forward uctl -> stream and stream -> uctl without simulating
int run_relay(int uctl_fd, int stream_fd, int verbose);
