// selftest.h - C++ USB host routine driving instance H over its SPI port
// (same register semantics as docs/info.md "Host mode"), enumerating and
// exercising the Gadget Zero firmware on instance D.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "gadget.h"
#include "sim.h"

struct SelftestResult {
    int passed = 0, failed = 0;
    uint64_t naks = 0, setup_retries = 0, errors = 0, dups = 0, xacts = 0;
};

// Runs inside an actor; returns when all checks ran (or on a fatal error).
// `res` is updated as checks run, so it is valid even if the sim stops early.
void run_selftest(Chip& h, GadgetZero& gz, const GadgetCfg& cfg, int verbose, SelftestResult& res);
