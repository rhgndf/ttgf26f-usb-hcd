// transport.cpp - uctl / stream transports, H-side bridge and relay.
// SPDX-License-Identifier: Apache-2.0
#include "transport.h"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

// ------------------------------------------------------------ fd helpers
bool write_all(int fd, const void* buf, size_t n) {
    const uint8_t* p = (const uint8_t*)buf;
    while (n) {
        ssize_t w = write(fd, p, n);
        if (w < 0) {
            if (errno == EINTR || errno == EAGAIN) continue;
            return false;
        }
        p += w; n -= (size_t)w;
    }
    return true;
}

bool read_full(int fd, void* buf, size_t n) {
    uint8_t* p = (uint8_t*)buf;
    while (n) {
        ssize_t r = read(fd, p, n);
        if (r < 0) {
            if (errno == EINTR) { if (g_quit) return false; continue; }
            return false;
        }
        if (r == 0) return false;   // EOF
        p += r; n -= (size_t)r;
    }
    return true;
}

static speed_t baud_const(int baud) {
    switch (baud) {
    case 9600: return B9600;       case 19200: return B19200;
    case 38400: return B38400;     case 57600: return B57600;
    case 115200: return B115200;   case 230400: return B230400;
    case 460800: return B460800;   case 921600: return B921600;
    case 1000000: return B1000000; case 1500000: return B1500000;
    case 2000000: return B2000000; case 3000000: return B3000000;
    case 4000000: return B4000000;
    default: return 0;
    }
}

// "fd:N": use an inherited descriptor (test harnesses, socketpairs)
static int inherited_fd(const std::string& spec) {
    return spec.rfind("fd:", 0) == 0 ? atoi(spec.c_str() + 3) : -1;
}

int open_stream(const std::string& spec, int baud) {
    if (inherited_fd(spec) >= 0) return inherited_fd(spec);
    if (spec.rfind("unix:", 0) == 0) {
        std::string path = spec.substr(5);
        int s = socket(AF_UNIX, SOCK_STREAM, 0);
        if (s < 0) { perror("socket"); return -1; }
        sockaddr_un a{};
        a.sun_family = AF_UNIX;
        if (path.size() >= sizeof a.sun_path) { fprintf(stderr, "socket path too long\n"); return -1; }
        strcpy(a.sun_path, path.c_str());
        unlink(path.c_str());
        if (bind(s, (sockaddr*)&a, sizeof a) < 0 || listen(s, 1) < 0) {
            perror(path.c_str()); close(s); return -1;
        }
        fprintf(stderr, "cosim: listening on %s, waiting for one connection...\n", path.c_str());
        int c;
        do c = accept(s, nullptr, nullptr); while (c < 0 && errno == EINTR && !g_quit);
        if (c < 0) { perror("accept"); close(s); return -1; }
        close(s);
        fprintf(stderr, "cosim: client connected\n");
        return c;
    }
    int fd = open(spec.c_str(), O_RDWR | O_NOCTTY);
    if (fd < 0) { perror(spec.c_str()); return -1; }
    if (isatty(fd)) {
        termios t;
        if (tcgetattr(fd, &t) == 0) {
            cfmakeraw(&t);
            t.c_cflag |= CLOCAL | CREAD;
            t.c_cflag &= ~CRTSCTS;
            t.c_iflag &= ~(IXON | IXOFF | IXANY);
            t.c_cc[VMIN] = 1;
            t.c_cc[VTIME] = 0;
            if (baud) {
                speed_t sp = baud_const(baud);
                if (!sp) fprintf(stderr, "cosim: unsupported baud %d, keeping current\n", baud);
                else cfsetspeed(&t, sp);
            }
            if (tcsetattr(fd, TCSANOW, &t) < 0) perror("tcsetattr");
            tcflush(fd, TCIOFLUSH);
        }
    }
    return fd;
}

int open_uctl(const std::string& path) {
    if (inherited_fd(path) >= 0) return inherited_fd(path);   // e.g. a SOCK_SEQPACKET end
    int fd = open(path.c_str(), O_RDWR);
    if (fd < 0) perror(path.c_str());
    return fd;
}

// ------------------------------------------------------------ mailbox
bool Mailbox::put(uint32_t s, const uint8_t* d, uint32_t n) {
    // at most one request is outstanding, so the slot is normally free; if
    // the other side pipelines anyway, hold this one until the sim took it
    while (full.load(std::memory_order_acquire)) {
        if (g_quit) return false;
        std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
    seq = s;
    len = n;
    memcpy(data, d, n);
    full.store(1, std::memory_order_release);
    return true;
}

static void dump_frame(const char* tag, uint32_t seq, const uint8_t* d, uint32_t n) {
    char s[3 * 24 + 8];
    int k = 0;
    for (uint32_t i = 0; i < n && i < 24; i++) k += snprintf(s + k, sizeof s - k, " %02x", d[i]);
    fprintf(stderr, "  %s seq %u len %u:%s%s\n", tag, seq, n, s, n > 24 ? " ..." : "");
}

// ------------------------------------------------------------ readers
void start_uctl_reader(int fd, Mailbox* mb, int verbose) {
    std::thread([fd, mb, verbose] {
        std::vector<uint8_t> buf(8 + FRAME_MAX + 64);   // read() needs >= 8+4096
        for (;;) {
            ssize_t n = read(fd, buf.data(), buf.size());
            if (n < 0 && errno == EINTR) { if (g_quit) return; continue; }
            if (n <= 0) {
                fprintf(stderr, "cosim: uctl read: %s\n", n ? strerror(errno) : "EOF");
                g_quit = true;
                return;
            }
            uint32_t len = n >= 8 ? get_le32(&buf[0]) : 0, seq = n >= 8 ? get_le32(&buf[4]) : 0;
            if (n < 8 || len > FRAME_MAX || (size_t)n != 8 + len) {
                fprintf(stderr, "cosim: uctl: bad request frame (read %zd bytes, len %u), dropped\n", n, len);
                continue;
            }
            if (verbose >= 3) dump_frame("req", seq, &buf[8], len);
            if (!mb->put(seq, &buf[8], len)) return;
        }
    }).detach();
}

void start_stream_reader(int fd, Mailbox* mb, int verbose) {
    std::thread([fd, mb, verbose] {
        std::vector<uint8_t> buf(FRAME_MAX);
        for (;;) {
            uint8_t hdr[8];
            if (!read_full(fd, hdr, 8)) {
                fprintf(stderr, "cosim: stream closed\n");
                g_quit = true;
                return;
            }
            uint32_t len = get_le32(hdr), seq = get_le32(hdr + 4);
            if (len > FRAME_MAX) {
                fprintf(stderr, "cosim: stream desync: request len %u > %u\n", len, FRAME_MAX);
                g_quit = true;
                return;
            }
            if (!read_full(fd, buf.data(), len)) {
                fprintf(stderr, "cosim: stream closed mid-frame\n");
                g_quit = true;
                return;
            }
            if (verbose >= 3) dump_frame("req", seq, buf.data(), len);
            if (!mb->put(seq, buf.data(), len)) return;
        }
    }).detach();
}

// ------------------------------------------------------------ bridge
void HostBridge::send(const uint8_t* buf, size_t n) {
    bool ok;
    if (uctl_) {   // one frame per write() call
        ssize_t w;
        do w = write(fd_, buf, n); while (w < 0 && errno == EINTR);
        ok = (w == (ssize_t)n);
    } else {
        ok = write_all(fd_, buf, n);
    }
    if (!ok) {
        fprintf(stderr, "cosim: response write failed: %s\n", strerror(errno));
        g_quit = true;
    }
}

void HostBridge::complete() {
    uint32_t n = mb.len;
    put_le32(out_, FT_SPI);
    put_le32(out_ + 4, mb.seq);
    memcpy(out_ + 8, sim_.hspi.rx(), n);
    if (verbose_ >= 2) {
        sim_.log("H", "spi frame seq %u len %u", mb.seq, n);
        if (verbose_ >= 3) dump_frame("rsp", mb.seq, out_ + 8, n);
    }
    send(out_, 8 + n);
    frames++;
    bytes += n;
    inflight_ = false;
    mb.full.store(0, std::memory_order_release);
}

void HostBridge::int_rise() {
    uint8_t f[8];
    put_le32(f, FT_IRQ);
    put_le32(f + 4, 0);
    if (verbose_ >= 2) sim_.log("H", "INT rising edge -> event frame");
    send(f, 8);
    events++;
}

// ------------------------------------------------------------ relay
int run_relay(int ufd, int sfd, int verbose) {
    static std::atomic<uint32_t> pending_len{0};
    static std::atomic<uint64_t> n_req{0};
    // uctl -> stream
    std::thread([ufd, sfd, verbose] {
        std::vector<uint8_t> buf(8 + FRAME_MAX + 64);
        for (;;) {
            ssize_t n = read(ufd, buf.data(), buf.size());
            if (n < 0 && errno == EINTR) { if (g_quit) return; continue; }
            if (n <= 0) {
                fprintf(stderr, "relay: uctl read: %s\n", n ? strerror(errno) : "EOF");
                g_quit = true;
                return;
            }
            uint32_t len = n >= 8 ? get_le32(&buf[0]) : 0;
            if (n < 8 || len > FRAME_MAX || (size_t)n != 8 + len) {
                fprintf(stderr, "relay: bad request frame (read %zd, len %u), dropped\n", n, len);
                continue;
            }
            pending_len.store(len);   // before the request can be answered
            if (verbose >= 2) dump_frame("req", get_le32(&buf[4]), &buf[8], len);
            if (!write_all(sfd, buf.data(), (size_t)n)) {
                fprintf(stderr, "relay: stream write: %s\n", strerror(errno));
                g_quit = true;
                return;
            }
            n_req++;
        }
    }).detach();

    // stream -> uctl (this thread)
    std::vector<uint8_t> f(8 + FRAME_MAX);
    uint64_t n_rsp = 0, n_evt = 0;
    while (!g_quit) {
        if (!read_full(sfd, f.data(), 8)) {
            if (!g_quit) fprintf(stderr, "relay: stream closed\n");
            break;
        }
        uint32_t type = get_le32(&f[0]);
        size_t n = 8;
        if (type == FT_SPI) {
            uint32_t len = pending_len.load();
            if (!read_full(sfd, &f[8], len)) { fprintf(stderr, "relay: stream closed mid-frame\n"); break; }
            n += len;
            n_rsp++;
        } else if (type == FT_IRQ) {
            n_evt++;
        } else {
            fprintf(stderr, "relay: stream desync: response type %u\n", type);
            break;
        }
        if (verbose >= 2) fprintf(stderr, "relay: rsp type %u seq %u len %zu\n", type, get_le32(&f[4]), n - 8);
        ssize_t w;
        do w = write(ufd, f.data(), n); while (w < 0 && errno == EINTR && !g_quit);
        if (w != (ssize_t)n) { fprintf(stderr, "relay: uctl write: %s\n", strerror(errno)); break; }
    }
    fprintf(stderr, "relay: %llu requests, %llu responses, %llu events\n",
            (unsigned long long)n_req.load(), (unsigned long long)n_rsp, (unsigned long long)n_evt);
    return g_quit ? 0 : 1;
}
