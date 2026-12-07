# Linux host controller driver and QEMU test rig

`ttusb-hcd.c` is a Linux USB host controller driver (HCD) for the chip in
host mode, attached over SPI. It registers a one-port full-speed root hub
and runs the ordinary Linux USB stack (enumeration, class drivers, usbfs)
on top of the chip's one-transaction-per-command interface.

## Background

* Linux's USB stack (**usbcore**) talks to USB hardware through a **host
  controller driver (HCD)**. It hands the HCD **URBs** (*USB request
  blocks*): one transfer each, such as "read 512 bytes from bulk endpoint
  0x81". The HCD turns each URB into transactions on the bus and gives it
  back when it is done. Every HCD also presents a **root hub**, the ports
  the controller has; this chip has one.
* The chip sits on an **SPI bus**, so the HCD is also an **SPI device
  driver**: it asks the kernel's **SPI core** to run SPI messages for it. An
  **SPI controller driver** (here `spi-uctl`) moves those messages on a
  real or, here, simulated bus.
* **QEMU** runs a whole Linux system as a virtual machine (the **guest**);
  **KVM** is the Linux feature that lets it run guest code at near-native
  speed (not available in this rig, see below). The guest boots from a
  small **initramfs**, a RAM-disk root filesystem built by
  `mkinitramfs.sh`.
* **Verilator** compiles the chip's Verilog into a fast C++ model, so the
  chip can be simulated for the many millions of clock cycles a Linux test
  run needs (see `../cosim`).
* **Gadget Zero** is a standard USB test device (Linux's own `g_zero`
  gadget), and **usbtest** is the host-side driver that tests a USB host
  against it; `testusb` is its command-line front end.

## How it is tested

Because there is no silicon yet, the driver is tested against the chip's
RTL: a QEMU guest runs the real driver, and its SPI bus is served by a
Verilator model of the chip (`../cosim`). A second instance of the chip,
in device mode with small C++ firmware, plays a *Gadget Zero* compatible
device on the simulated USB cable, so Linux's own `usbtest` driver and
`testusb` tool can exercise the host controller end to end.

```
 QEMU guest (Linux 7.3.7)                        Verilator model (sw/cosim)
 ┌──────────────────────────────────┐            ┌────────────────────────────┐
 │ testusb ─ usbtest ─ usbcore      │            │  chip H (host)   chip D    │
 │             │                    │   SPI      │  SPI pins ◄──┐   (device)  │
 │        ttusb-hcd ── spi core ────┼─ frames ──►│  D+/D- ◄═════╪═► D+/D-     │
 │                     spi-uctl     │            │  INT pin ────┘   firmware: │
 │                  /dev/spi-uctl   │◄── IRQ ────│                  GadgetZero│
 └──────────────────────────────────┘            └────────────────────────────┘
```

The model runs either inside the guest (`guest` mode: it serves
`/dev/spi-uctl` directly) or natively on the QEMU host (`relay` mode: a
copy of the binary in the guest forwards the SPI frames over a second
serial port to a unix socket). QEMU here has no KVM, so `relay` is the
default and about 3.5 times faster.

## Files

| File | What |
|------|------|
| `ttusb-hcd.c` | the HCD: SPI driver + `hc_driver` (modalias `ttusb-hcd`, DT compatible `rhgndf,ttusb-hcd`) |
| `spi-uctl.c` | test-only SPI controller whose bus is a userspace process (`/dev/spi-uctl`); instantiates the `ttusb-hcd` device with an `irq_sim` interrupt the model fires |
| `qemu/guest.config` | kernel config fragment for the guest (merge onto `tinyconfig`) |
| `qemu/run-qemu.sh` | builds modules + initramfs, starts the model, boots the guest; exits 0 if the guest tests passed |
| `qemu/mkinitramfs.sh` | busybox initramfs with the modules, `usbtest.ko`, `testusb`, `replug` and the static model binary |
| `qemu/guest-test.sh` | guest side: load modules, start the model or the relay, wait for enumeration, run usbtest cases, replug, unload/reload |
| `qemu/replug.c` | sends the model's vendor request 0x5d: the device disconnects for a while and comes back |

## Driver design

Modelled on `drivers/usb/host/max3421-hcd.c` (another SPI host controller):

* All SPI I/O runs in one kthread; the HCD callbacks (atomic context) only
  queue URBs and wake it. The interrupt handler only wakes the thread, and
  the thread reads and clears `IRQ` until it reads 0 before it sleeps, so
  edge and level interrupts both work; without an interrupt it polls every
  `poll_ms`.
* One transaction at a time: `LEN`+`DATA` are adjacent, so one SPI burst
  loads a packet; `ADDR`+`CMD` are adjacent, so one burst starts it; one
  8-byte read from `STATUS` returns `IRQ`, `RESULT` and `LEN` together.
* Control transfers run SETUP / data / status stages in software; bulk and
  interrupt transfers are split into packets of `wMaxPacketSize` (<= 64).
  Data toggles live in the USB core (`usb_gettoggle`); an IN packet with
  the wrong toggle is a retransmission and is dropped. A transaction that
  completes after its URB was unlinked still updates the toggles.
* NAKs are retried at once `nak_fast` times, then the endpoint waits for
  the next frame; interrupt endpoints wait `bInterval` frames. SOF
  interrupts are enabled only while some endpoint is waiting.
* Timeouts and bad packets are retried in the next frame, 3 times, then
  fail with `-ETIME` / `-EPROTO`; STALL is `-EPIPE`, babble `-EOVERFLOW`.
* Root hub port: connect / disconnect from `STATUS` (`SE0_LONG`, `DP`,
  `DM`) on `IRQ.LINE`; bus reset drives SE0 for `reset_ms`, then enables
  SOFs; port power drives `VBUS_EN`.
* Not supported: isochronous transfers, low-speed devices, suspend.

## Running the test

Requirements (Ubuntu 24.04): `qemu-system-x86 flex bison bc libelf-dev
libssl-dev busybox-static cpio verilator`.

Build a small guest kernel once (6.8 and later work; the results below are
from 7.3.7, the latest stable release when they were taken). `O=` keeps
the build out of the source tree, and `KDIR` below is that build
directory:

```bash
git clone --depth 1 --branch v7.3.7 \
    https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git
cd linux
make O=$HOME/kbuild tinyconfig
scripts/kconfig/merge_config.sh -O $HOME/kbuild -m $HOME/kbuild/.config \
    /path/to/sw/linux/qemu/guest.config
make O=$HOME/kbuild olddefconfig
make O=$HOME/kbuild -j"$(nproc)" bzImage modules
```

Build the chip model (`make -C ../cosim all static`), then for example:

```bash
KDIR=$HOME/kbuild ./qemu/run-qemu.sh relay tests=$(seq -s, 0 29)
```

Guest options go on the command line as `name=value` (see
`guest-test.sh`): `tests=` (default 0-4, 9, 10, 13, 14, 21, 29), `count=`
(10), `size=` (512), `vary=` (64), `pattern=0|1` (1: the source sends
usbtest's `i % 63` pattern and usbtest checks every IN byte), `irq=0` (run
the HCD polled), `replug=0` / `reload=0` (skip those steps), and kernel
parameters such as `ttusb_hcd.dyndbg=+p` for driver debug messages.

## Results

Linux 7.3.7 guest, relay mode, `count=10 size=512 vary=64`:

| Run | Options | usbtest cases | Replug | Unload/reload | Kernel warnings |
|-----|---------|---------------|--------|---------------|-----------------|
| A | `pattern=1`, interrupt | 24 run, 24 pass | pass | pass | none |
| B | `pattern=0` (27, 28 only) | 2 run, 2 pass | - | - | none |
| C | `pattern=1`, polled | 24 run, 24 pass | pass | pass | none |

Guest mode (model inside the guest, `count=5`) passed tests 0, 1, 2, 9, 14,
25 and 26, the replug and the unload/reload steps.

| Test | What | Run A, s |
|------|------|---------:|
| 0 | NOP | 0.2 |
| 1, 2 | bulk OUT / IN, 512 bytes | 0.9, 0.8 |
| 3, 4 | bulk OUT / IN, lengths 64..512 | 0.6, 0.5 |
| 5, 6 | scatterlists of 32 x 512 bytes, OUT / IN | 22.0, 21.3 |
| 7, 8 | scatterlists, varying lengths | 10.4, 10.8 |
| 9 | chapter 9 control requests | 1.3 |
| 10 | 32 queued control requests, including STALLs and short reads | 4.9 |
| 11, 12 | unlink bulk IN / OUT URBs in flight | 0.2, 0.2 |
| 13 | set / clear endpoint halt | 5.4 |
| 14 | vendor control OUT + read back, 1..512 bytes | 1.2 |
| 17-20 | bulk with odd buffer addresses | 0.8-0.9 |
| 21 | control with odd buffer addresses | 1.2 |
| 24 | unlink from 32-deep bulk OUT queues | 21.7 |
| 25, 26 | interrupt OUT / IN (bInterval 4) | 0.8, 0.9 |
| 27, 28 | bulk OUT / IN throughput (run B) | 21.6, 21.8 |
| 29 | data toggle cleared between bulk writes | 0.8 |
| 15, 16, 22, 23 | isochronous: not applicable | - |

The replug step has the device drop its pull-up for 50 ms of simulated
time: the hub sees the disconnect, the device re-enumerates with a new
address and tests 9 and 2 pass on it. The reload step removes the HCD
while a bulk read is running (`testusb` gets `ENODEV`), loads it again
and runs tests 9 and 1. The guest kernel runs with lockdep and
sleep-in-atomic checking; any kernel warning fails the run.

The model reported no bus contention and no duplicated OUT packets in
any run. Simulated time runs at about 1/8 of real time, and in relay
mode the SPI frames cross a 115200-baud serial port, so the times above
measure the test rig, not the chip. On hardware, a 64-byte OUT packet
costs about 78 bytes of SPI traffic (about 160 us at 4 MHz) plus about
60 us on the bus, so expect at most about 300 kB/s, less the Linux SPI
stack's per-message overhead.

### What the co-simulation found

* HCD: a URB unlinked while its packet was on the wire was given back
  without accounting for that packet, so the data toggles went out of
  step with the device and the next URB lost its first packet (fixed).
* HCD: back-to-back retries of a SETUP that got no handshake can all
  land in the few microseconds a device needs to re-arm; errors are now
  retried in the next frame.
* RTL: `IRQ.LINE` fired on ordinary packet traffic, about once per
  packet received after an idle bus: the line-state check compared the
  live line in the cycle the idle counter still read 127. Fixed in
  `src/usb_sie.v`, with a check in `test_device_setup_out`. The device
  firmware's SPI traffic in the full run dropped from about 206k to 44k
  transactions.

### Not covered

Isochronous transfers and low-speed devices (not supported by the
driver), suspend / resume, external hubs, and real-hardware timing (SPI
controller latency, interrupt latency, an actual USB PHY).
