// main.cpp - cosim entry point: option parsing and mode dispatch.
//   --selftest                 C++ host drives H, Gadget Zero firmware drives D
//   --uctl DEV                 H's SPI comes from the Linux misc device DEV
//   --stream PATH|unix:PATH    H's SPI frames over a tty / UNIX socket
//   --relay --uctl DEV --stream PATH   no simulation: forward frames
// SPDX-License-Identifier: Apache-2.0
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <getopt.h>
#include <string>
#include <unistd.h>

#include "gadget.h"
#include "selftest.h"
#include "sim.h"
#include "transport.h"

static void usage(const char* p) {
    fprintf(stderr,
        "usage: %s MODE [options]\n"
        "modes:\n"
        "  --selftest              built-in host enumerates and tests the device; exit 0 = PASS\n"
        "  --uctl DEV              serve H's SPI from the uctl misc device (e.g. /dev/spi-uctl)\n"
        "  --stream PATH           serve H's SPI frames over a tty, or unix:PATH (listen, accept one)\n"
        "  --relay --uctl DEV --stream PATH   forward frames, no simulation\n"
        "options:\n"
        "  -v, --verbose           device firmware events (repeat: per-packet, SPI frames, frame dumps)\n"
        "  --trace FILE            waveform dump (needs the `make trace` binary)\n"
        "  --max-ms N              stop after N ms of simulated time\n"
        "  --stats-ms N            stats line every N ms sim time (default 1000 with -v)\n"
        "  --pattern 0|1           bulk IN data: 0 zeros, 1 (i %% 64) %% 63 (gadget zero pattern=1)\n"
        "  --ep0-mps 8|16|32|64    bMaxPacketSize0 (default %d)\n"
        "  --baud N                tty speed for --stream (default: keep)\n", p, GZ_EP0_MPS);
}

static void on_signal(int) { g_quit = true; }

int main(int argc, char** argv) {
    bool selftest = false, relay = false;
    std::string uctl, stream, trace;
    int verbose = 0, baud = 0;
    double max_ms = 0, stats_ms = -1;
    GadgetCfg gcfg;

    enum { O_SELF = 256, O_UCTL, O_STREAM, O_RELAY, O_TRACE, O_MAXMS, O_STATS, O_PAT, O_MPS, O_BAUD };
    static const option opts[] = {
        {"selftest", no_argument, nullptr, O_SELF},
        {"uctl", required_argument, nullptr, O_UCTL},
        {"stream", required_argument, nullptr, O_STREAM},
        {"relay", no_argument, nullptr, O_RELAY},
        {"verbose", no_argument, nullptr, 'v'},
        {"trace", required_argument, nullptr, O_TRACE},
        {"max-ms", required_argument, nullptr, O_MAXMS},
        {"stats-ms", required_argument, nullptr, O_STATS},
        {"pattern", required_argument, nullptr, O_PAT},
        {"ep0-mps", required_argument, nullptr, O_MPS},
        {"baud", required_argument, nullptr, O_BAUD},
        {"help", no_argument, nullptr, 'h'},
        {nullptr, 0, nullptr, 0},
    };
    for (int c; (c = getopt_long(argc, argv, "vh", opts, nullptr)) != -1;) {
        switch (c) {
        case O_SELF: selftest = true; break;
        case O_UCTL: uctl = optarg; break;
        case O_STREAM: stream = optarg; break;
        case O_RELAY: relay = true; break;
        case 'v': verbose++; break;
        case O_TRACE: trace = optarg; break;
        case O_MAXMS: max_ms = atof(optarg); break;
        case O_STATS: stats_ms = atof(optarg); break;
        case O_PAT: gcfg.pattern = atoi(optarg); break;
        case O_MPS: gcfg.ep0_mps = atoi(optarg); break;
        case O_BAUD: baud = atoi(optarg); break;
        default: usage(argv[0]); return c == 'h' ? 0 : 2;
        }
    }
    int modes = selftest + relay + (!relay && !uctl.empty()) + (!relay && !stream.empty());
    if (modes != 1 || (relay && (uctl.empty() || stream.empty()))) { usage(argv[0]); return 2; }
    gcfg.verbose = verbose;

    struct sigaction sa {};
    sa.sa_handler = on_signal;   // no SA_RESTART: blocked reads return EINTR
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    signal(SIGPIPE, SIG_IGN);

    // ---------------------------------------------------------- relay
    if (relay) {
        int ufd = open_uctl(uctl);
        if (ufd < 0) return 1;
        int sfd = open_stream(stream, baud);
        if (sfd < 0) return 1;
        fprintf(stderr, "cosim: relaying %s <-> %s\n", uctl.c_str(), stream.c_str());
        return run_relay(ufd, sfd, verbose);
    }

    // ---------------------------------------------------------- simulation
    SimOptions so;
    so.verbose = verbose;
    so.trace = trace;
    if (max_ms > 0) so.max_cycles = (uint64_t)(max_ms * CYC_PER_MS);
    else if (selftest) so.max_cycles = 5000 * CYC_PER_MS;   // selftest watchdog
    if (stats_ms < 0) stats_ms = verbose ? 1000 : 0;
    so.stats_cycles = (uint64_t)(stats_ms * CYC_PER_MS);

    int io_fd = -1;
    if (!uctl.empty()) io_fd = open_uctl(uctl);
    else if (!stream.empty()) io_fd = open_stream(stream, baud);
    if (!selftest && io_fd < 0) return 1;

    Sim sim(so);
    Chip hchip(sim, sim.hspi, &sim.top->h_int, "H");
    Chip dchip(sim, sim.dspi, &sim.top->d_int, "D");
    GadgetZero gz(dchip, gcfg);
    Actor dev(sim, "device", [&] { gz.run(); });
    sim.add_actor(&dev);
    sim.reset();

    HostBridge* bridge = nullptr;
    SelftestResult res;
    bool host_done = false;
    Actor* host = nullptr;
    if (selftest) {
        host = new Actor(sim, "host", [&] {
            run_selftest(hchip, gz, gcfg, verbose, res);
            host_done = true;
            sim.stop();
        });
        sim.add_actor(host);
    } else {
        bridge = new HostBridge(sim, io_fd, !uctl.empty(), verbose);
        if (!uctl.empty()) start_uctl_reader(io_fd, &bridge->mb, verbose);
        else start_stream_reader(io_fd, &bridge->mb, verbose);
        sim.set_bridge(bridge);
        sim.on_h_int_rise = [bridge] { bridge->int_rise(); };
        fprintf(stderr, "cosim: simulating; H's SPI is served from %s\n",
                uctl.empty() ? stream.c_str() : uctl.c_str());
    }
    sim.on_stats = [&] {
        gz.print_stats();
        if (bridge)
            fprintf(stderr, "  host bridge: %llu SPI frames (%llu bytes), %llu INT events, H SPI %llu xfers\n",
                    (unsigned long long)bridge->frames, (unsigned long long)bridge->bytes,
                    (unsigned long long)bridge->events, (unsigned long long)sim.hspi.xfers);
    };

    sim.run();

    double wall = sim.wall_s();
    double cps = sim.cycle / (wall > 0 ? wall : 1);
    fprintf(stderr, "\n==== cosim summary ====\n");
    fprintf(stderr, "sim time %.3f ms (%llu cycles) in %.2f s wall: %.2f Mcycles/s = %.1f ms of USB time per second\n",
            sim.ms(), (unsigned long long)sim.cycle, wall, cps / 1e6, cps / CYC_PER_MS);
    fprintf(stderr, "bus contention: %u clocks with both drivers on (%u with conflicting levels)\n",
            sim.contention(), sim.conflict());
    fprintf(stderr, "SPI: H %llu transactions / %llu bytes, D %llu transactions / %llu bytes\n",
            (unsigned long long)sim.hspi.xfers, (unsigned long long)sim.hspi.bytes,
            (unsigned long long)sim.dspi.xfers, (unsigned long long)sim.dspi.bytes);
    sim.on_stats();
    int rc = 0;
    if (selftest) {
        bool pass = host_done && res.failed == 0 && res.passed > 0 && sim.contention() == 0;
        fprintf(stderr, "host: %llu transactions, %llu NAKs retried, %llu SETUP retries (no handshake), "
                        "%llu errors, %llu duplicate DATA dropped\n",
                (unsigned long long)res.xacts, (unsigned long long)res.naks,
                (unsigned long long)res.setup_retries, (unsigned long long)res.errors,
                (unsigned long long)res.dups);
        if (!host_done) fprintf(stderr, "selftest did not finish (sim time limit %.0f ms)\n", so.max_cycles / 48000.0);
        fprintf(stderr, "checks: %d passed, %d failed\nSELFTEST %s\n", res.passed, res.failed,
                pass ? "PASS" : "FAIL");
        rc = pass ? 0 : 1;
    }
    sim.finish();   // close the trace file
    fflush(stderr);
    // reader threads may be blocked in read(): leave without unwinding them
    _exit(rc);
}
