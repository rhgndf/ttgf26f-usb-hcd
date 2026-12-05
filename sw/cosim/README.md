# cosim: Verilator host+device co-simulation harness

Cycle-accurate co-simulation of two `tt_um_rhgndf_usb_hcd` chips on one USB
cable, built so the Linux HCD driver can talk to chip **H** (host mode) over
SPI while chip **D** runs a Gadget-Zero-compatible device firmware.

```
 Linux guest                      cosim (one process, one thread for the model)
 HCD driver ── regmap/SPI ──┐     ┌──────────────────────────────────────────────┐
 spi-uctl kernel module     │     │  reader thread ──mailbox──┐                  │
   /dev/spi-uctl ───────────┼──▶  │  (uctl / stream)          ▼                  │
        (or relay over a    │     │                     HostBridge ─▶ SPI master H ─┐
         tty / unix socket) │ ◀── │  responses + INT events (sim thread)           │
                            │     │                                                ▼
                            │     │   cosim_top.v:  [ H: tt_um_rhgndf_usb_hcd ]──D+/D-──[ D: tt_um_... ]
                            │     │                                                ▲
                            │     │   Gadget Zero firmware (actor) ─▶ SPI master D ─┘
                            │     └──────────────────────────────────────────────┘
```

* **cosim_top.v**: both instances share the 48 MHz `clk`/`rst_n`. D+/D- are
  resolved as `H drives ? H : D drives ? D : D's PULLUP ? 1 : 0` (D- pulls down
  to 0). Each instance sees the resolved bus on `uio_in[1:0]`, SDA=1, SCL=1,
  VBUS=1, I2C address 0. `contention` counts clocks where both instances drive
  D+ or D-. `conflict` counts the subset where the driven levels differ.
* **sim.h / sim.cpp**: `tick()` runs one clock: apply the SPI pins, rising
  edge, step both SPI masters, falling edge. The SPI masters are cycle-driven
  engines: mode 0, MSB first, SCK = clk/12 (6 clocks low with COPI set, 6 high,
  CIPO sampled at the end of the high phase), CS_N held low around the whole
  transaction with 10-clock setup, hold and gap. Both engines and the USB bus
  advance together.
* **Actors**: device firmware and the selftest host are ordinary blocking C++
  running on `ucontext` coroutines. A register read or write starts an SPI
  transaction and blocks, and the scheduler keeps ticking the whole design
  until the transaction ends. Wait conditions (SPI done, delay, INT pin) are
  checked every clock without a context switch.
* **gadget.cpp**: the Gadget Zero firmware for D. **selftest.cpp**: a small
  USB host for H. **transport.cpp**: the frame protocol, the uctl and stream
  readers, the H bridge and the relay.

## Build

```
make            # obj_dir/cosim        (native, -O3, single-threaded model)
make static     # cosim-static         (statically linked, for a busybox initramfs)
make trace      # obj_dir_trace/cosim-trace  (FST tracing: --trace out.fst)
make selftest   # build + ./obj_dir/cosim --selftest
```

Needs Verilator 5.x, g++ with C++17, and for `make static` the static libc,
libstdc++ and libatomic. `ldd cosim-static` reports "not a dynamic executable".
Extra compiler flags can be passed with `make USER_CFLAGS=-march=native`, which
gains only about 2%.

## Modes

```
cosim --selftest [-v] [--pattern 0|1] [--ep0-mps 8|16|32|64]
cosim --uctl /dev/spi-uctl [-v]                 # sim inside the guest
cosim --stream unix:/tmp/cosim.sock [-v]        # sim on the QEMU host (listens, accepts 1)
cosim --stream /dev/ttyS1 [--baud 115200]       # sim on the other end of a serial line
cosim --relay --uctl /dev/spi-uctl --stream /dev/ttyS1   # in the guest: forward only
```

Options: `-v` logs device firmware events (SETUPs, control completions,
STALLs, re-arm switches, resets, halts). `-v -v` adds every arm, bulk packets,
NAK hints and every bridge frame. `-v -v -v` adds hex dumps of frames.
`--max-ms N` stops after N ms of simulated time. `--stats-ms N` prints a stats
line every N ms of sim time (default 1000 with `-v`): sim ms, cycles/s,
contention and firmware counters. `--trace FILE` writes a waveform (trace
build only). `--pattern` and `--ep0-mps` configure the firmware.

A transport path of the form `fd:N` uses an already open descriptor. This is a
test hook: `frame_client.py --spawn` uses a `SOCK_SEQPACKET` socketpair as a
stand-in for the uctl device, because it has the same one-frame-per-`read()`
and one-frame-per-`write()` semantics.

The simulation free-runs. Simulated time advances as fast as the model
runs, about 100-120 ms of USB time per wall second, whether or not Linux is
sending anything. SIGINT or SIGTERM prints a summary and exits.

## Frame protocol (H's SPI port)

All fields are little-endian `u32`.

| Direction | Frame |
|-----------|-------|
| Linux → sim | `len, seq, tx[len]` (`len` ≤ 4096): **one complete SPI message**: CS_N low, shift `len` bytes, CS_N high |
| sim → Linux | `type=0, seq, rx[len]`: the CIPO bytes for that request, with `seq` echoed. There is no length field, so the receiver uses the request's `len`. |
| sim → Linux | `type=1, seq=0`: H's INT pin (`uo[0]`) went 0→1. No payload. |

* At most one request may be outstanding: send the next one only after its
  `type=0` response arrives. The relay depends on this, because it takes the
  response length from the last request.
* `rx[0]` (clocked out during the command byte) is meaningless. For a read
  `[0x80|reg, 0, 0, ...]`, the register data starts at `rx[1]`.
* `type=1` frames can arrive at any time, including between a request and its
  response. INT is level-sensitive and only **edges** are reported: after an
  event, the driver must read IRQ, clear what it handles, and loop until
  `(IRQ & IRQ_EN) == 0` before waiting for the next event. Otherwise a bit that
  is still pending keeps INT high and no further event is ever sent.
* uctl mode: `read()` on the device returns exactly one request frame. The
  sim reads into an `8+4096`-byte buffer. Each `write()` carries exactly one
  response frame of `8+len` bytes, or 8 bytes for an event. Stream mode
  carries the same bytes back to back, and partial reads are handled. A tty is
  switched to raw mode, so all byte values pass through. A stream that loses
  sync cannot recover, because the frames carry no magic number. A bad request
  length (> 4096) or an unknown response type makes the side that detects it
  exit with a "desync" message.
* The sim thread never makes a syscall per clock. It polls an atomic mailbox
  flag, and the reader thread blocks in `read()`. Measured round trip over a
  seqpacket pair: about 12,000 two-byte frames/s (83 µs each). A frame of n
  bytes takes `n*96+30` sim clocks of SPI time, so a 65-byte DATA burst takes
  about 1.3 ms of wall time.

## Device firmware (instance D)

Gadget Zero identity: VID 0x0525, PID 0xa4a0, bcdUSB 2.00, bDeviceClass 0xff,
bMaxPacketSize0 `GZ_EP0_MPS` (64, or `--ep0-mps 8`). Strings: 0 (langid
0x0409), 1 "tt_um_rhgndf_usb_hcd cosim", 2 "Gadget Zero", 3
"0123456789.0123456789.0123456789". One configuration (value 1, self-powered,
2 mA) with interface 0 (class 0xff) and two endpoints: bulk IN 0x81 (64, source)
and bulk OUT 0x01 (64, sink). The source sends 64-byte packets of zeros, or
`(i % 64) % 63` with `--pattern 1`. This must match usbtest's `pattern=`
module parameter. Every IN packet is 64 bytes, so use usbtest IN lengths that
are multiples of 64, as with a real gadget zero.

Requests:
* GET_DESCRIPTOR: device, config index 0 (truncated to wLength, ZLP when
  needed), strings 0-3. Everything else STALLs, including DEVICE_QUALIFIER,
  OTHER_SPEED_CONFIG, BOS, interface/endpoint descriptors, config index > 0,
  and string > 3.
* SET_ADDRESS: written to ADDR after the status stage completes.
* SET_CONFIGURATION 0/1 and SET_INTERFACE(0,0): reset both bulk toggles and
  clear halts. GET_CONFIGURATION and GET_INTERFACE are supported.
* GET_STATUS: device returns 0x0001; interface 0 and endpoints 0x00/0x80/0x81/0x01
  are supported, with the halt bit for the bulk endpoints.
* SET_FEATURE / CLEAR_FEATURE(ENDPOINT_HALT) on 0x81/0x01. Clearing also resets
  the toggle. CLEAR_FEATURE(HALT) on ep0 succeeds as a no-op.
* Vendor 0x5b (0x40, wValue=wIndex=0, wLength ≤ 4096) stores the data. Vendor
  0x5c (0xc0) returns wLength bytes of it (usbtest test 14).
* Anything else gets STALL on EP0 (`OP=3 EP0`). The next SETUP is still
  accepted.

How it drives the chip (details in the header comment of `gadget.cpp`):
* The firmware sleeps on D's INT pin (IRQ_EN = DONE|LINE|NAK). It reads
  IRQ..LEN in one burst and clears what it read. It then handles DONE, NAK or
  the bus reset (LINE with SE0_LONG=1), and re-arms.
* Only one operation can be armed at a time. An EP0 control stage in
  progress takes priority. Otherwise the firmware follows the token from the
  last IRQ.NAK (TOKEN register): IN EP1 → TX EP1 (STALL if halted), OUT EP1 →
  RX. The default is RX with ANY=1, which takes SETUP and OUT on any endpoint
  (ANY=0 while unconfigured or while 0x01 is halted). After a completion the
  same op is re-armed speculatively. Bulk streams therefore run without NAKs.
* Buffer 1 permanently holds the 64-byte source packet, so each bulk IN packet
  costs one CMD write instead of a 64-byte SPI burst. SBUF=1 only while TX EP1
  is armed. A SETUP accepted while TX EP1 is armed lands in buffer 1. The
  firmware reads it from there and reloads the source packet.
* Changing an op that is still armed: the firmware writes `CMD=0`, waits
  100 µs, then checks IRQ.DONE before touching buffers or SBUF (see the RTL
  notes below). This costs about 0.1-0.25 ms per switch, for example when the
  host moves from bulk OUT to bulk IN.

## What the Linux HCD must expect from this device and chip

* **Retry SETUP on RESULT.ERR=TIMEOUT.** Between a completion and its re-arm
  (about 27 µs of sim time), and during a 100 µs switch, nothing is armed. A
  SETUP then gets no handshake, per the docs table, and the host sees
  TIMEOUT. Use a "3 strikes" retry or more. IN and OUT are simply NAKed in
  that window.
* After SET_ADDRESS, the new address is live about 30 µs (sim) after the
  status stage. usbcore's settle delay covers that.
* NAK retry is software's job, and the firmware relies on seeing the host's
  NAKed tokens to decide what to arm. Do not stop polling an endpoint because
  it NAKs a few times.
* Concurrent bulk IN and bulk OUT traffic works, but every direction change
  costs a re-arm switch. Pure IN or pure OUT streams run at full speed.
* A STALL op covers one endpoint **number** in both directions. While 0x01
  is halted and armed as STALL, an IN to 0x81 would also see STALL (usbtest
  halts one endpoint at a time, so this does not matter in practice).
* No suspend or resume. The chip cannot do host-initiated resume, so keep
  SOFs on and do not autosuspend the root hub.

## Selftest

`./obj_dir/cosim --selftest` runs a C++ host on H, using the same register
sequences a driver would. It waits for attach, holds FORCE_SE0 for 2 ms, turns
SOF on, and then runs:
* GET_DESCRIPTOR(device, 64) at address 0, then SET_ADDRESS(5).
* Device, config (9, full, 255) and string descriptors, plus the STALL cases.
* GET/SET_CONFIGURATION, GET/SET_INTERFACE and GET_STATUS.
* 8 bulk OUT and 8 bulk IN packets, with the pattern checked.
* 0x5b/0x5c write and read-back at 100, 0, 300 and 64 bytes.
* Halt and clear on 0x81 and 0x01, including the STALLs while halted.
* Interleaved OUT/IN traffic, unconfigure (IN EP1 NAKs) and reconfigure.

It also requires 0 bus contention, and it prints a PASS/FAIL line per check
plus a summary. The exit code is 0 on pass. A run that has not finished after
5000 ms of sim time counts as a FAIL (change the limit with `--max-ms`). The
test passes with `--ep0-mps 8/16/64` and `--pattern 0/1`.

```
==== cosim summary ====
sim time 28.100 ms (1348798 cycles) in 0.26 s wall: 5.20 Mcycles/s = 108.3 ms of USB time per second
bus contention: 0 clocks with both drivers on (0 with conflicting levels)
SPI: H 1206 transactions / 9233 bytes, D 1491 transactions / 7439 bytes
  device: 1 resets, 43 SETUPs (35 done, 8 stalled), bulk IN 22 pkts, bulk OUT 16 pkts/1024 B (0 dup), ...
host: 347 transactions, 180 NAKs retried, 0 SETUP retries (no handshake), 0 errors, 0 duplicate DATA dropped
checks: 54 passed, 0 failed
SELFTEST PASS
```

`frame_client.py` plays the Linux side over the frame protocol, using only SPI
frames and INT events. It enumerates the device (device descriptor,
SET_ADDRESS, config descriptor):
`./frame_client.py --spawn uctl` (seqpacket in place of uctl),
`--spawn relay` (client ⇄ relay ⇄ `--stream` sim), or
`--unix PATH` (against a running `cosim --stream unix:PATH`).

## RTL notes (behaviour the firmware works around)

* **Device-mode disarm is not atomic and cannot be observed.** A token
  accepted before `CMD=0` still completes. The OUT/SETUP data is stored and
  ACKed, and the IN is ACKed, with DONE raised, because `rx_accept` and the
  completion use the SIE state, not CMD.OP (usb_sie.v:178-179, :472).
  `STATUS.BUSY` is host-only (usb_sie.v:519), so it reads 0. Measured: CMD=0
  written in the middle of an accepted OUT data packet still produced ACK,
  DONE and RESULT=OUT 64 bytes 100 µs later, and BUSY read 0.
* **SBUF is used live by the SIE** (usb_regs.v:119, :141). Flipping SBUF in
  the middle of an IN packet sent 36 bytes from buffer 1 and 28 from buffer 0
  with a valid CRC (host RESULT=DATA0, ERR=0). Never change SBUF or the active
  buffer's contents while an op is armed.
* TOKEN is rewritten on every token addressed to the device, including
  accepted ones, unless DONE is pending (usb_regs.v:254). After IRQ.NAK it
  names the latest token, not necessarily the one that was NAKed.
* IRQ.NAK is also raised when the device answers STALL (usb_sie.v:446-447,
  :453-455). The docs only say "NAKed or ignored".
