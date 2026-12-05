# Linux host controller driver and QEMU test rig

`ttusb-hcd.c` is a Linux USB host controller driver (HCD) for the chip in
host mode, attached over SPI. It registers a one-port full-speed root hub
and runs the ordinary Linux USB stack (enumeration, class drivers, usbfs)
on top of the chip's one-transaction-per-command interface.

Because there is no silicon yet, the driver is tested against the chip's
RTL: a QEMU guest runs the real driver, and its SPI bus is served by a
Verilator model of the chip (`../cosim`). A second instance of the chip,
in device mode with small C++ firmware, plays a *Gadget Zero* compatible
device on the simulated USB cable, so Linux's own `usbtest` driver and
`testusb` tool can exercise the host controller end to end.

```
 QEMU guest (Linux 6.8)                          Verilator model (sw/cosim)
 ┌──────────────────────────────────┐            ┌────────────────────────────┐
 │ testusb ─ usbtest ─ usbcore      │            │  chip H (host)   chip D    │
 │             │                    │   SPI      │  SPI pins ◄──┐   (device)  │
 │        ttusb-hcd ── spi core ────┼─ frames ──►│  D+/D- ◄═════╪═► D+/D-     │
 │                     spi-uctl     │            │  INT pin ────┘   firmware: │
 │                  /dev/spi-uctl   │◄── IRQ ────│                  GadgetZero│
 └──────────────────────────────────┘            └────────────────────────────┘
```

## Files

| File | What |
|------|------|
| `ttusb-hcd.c` | the HCD: SPI driver + `hc_driver` (modalias `ttusb-hcd`, DT compatible `rhgndf,ttusb-hcd`) |
| `spi-uctl.c` | test-only SPI controller whose bus is a userspace process (`/dev/spi-uctl`); instantiates the `ttusb-hcd` device with an `irq_sim` interrupt the simulator fires |
| `qemu/run-qemu.sh` | builds modules + initramfs and boots the guest |
| `qemu/mkinitramfs.sh` | busybox initramfs with the modules, `usbtest.ko`, `testusb` and the cosim binary |
| `qemu/guest-test.sh` | guest side: load modules, start the model or the relay, wait for enumeration, run usbtest cases |

## Driver design

Modelled on `drivers/usb/host/max3421-hcd.c` (another SPI host controller):

* All SPI I/O runs in one kthread; the HCD callbacks (atomic context) only
  queue URBs and wake it. The interrupt handler only wakes the thread, so
  an edge or level interrupt both work; without an interrupt the thread
  polls every `poll_ms`.
* One transaction at a time: `LEN`+`DATA` are adjacent, so one SPI burst
  loads a packet; `ADDR`+`CMD` are adjacent, so one burst starts it; one
  8-byte read from `STATUS` returns `IRQ`, `RESULT` and `LEN` together.
* Control transfers run SETUP / data / status stages in software; bulk and
  interrupt transfers are split into packets of `wMaxPacketSize` (<= 64).
  Data toggles live in the USB core (`usb_gettoggle`), an IN packet with
  the wrong toggle is a retransmission and is dropped.
* NAKs are retried immediately `nak_fast` times, then the endpoint waits
  for the next frame (interrupt endpoints wait `interval` frames); SOF
  interrupts are enabled only while some endpoint is waiting.
* Timeout / bad packet are retried 3 times (then `-ETIME` / `-EPROTO`),
  STALL is `-EPIPE`, overlong data is `-EOVERFLOW`.
* Root hub port: connect / disconnect from `STATUS` (`SE0_LONG`, `DP`,
  `DM`) on `IRQ.LINE`; bus reset drives SE0 for `reset_ms`, then enables
  SOFs; port power drives `VBUS_EN`.
* Not supported: isochronous transfers, low-speed devices, suspend.

## Running the test

Requirements (Ubuntu 24.04): `qemu-system-x86 flex bison bc libelf-dev
libssl-dev busybox-static cpio verilator`.

Build a small guest kernel once (any kernel from 6.8 on works; the
results below are from 7.3.7). `O=` keeps the build out of the source
tree, and `KDIR` below is that build directory:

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

Build the chip model (`make -C ../cosim all static`), then:

```bash
KDIR=$HOME/kbuild ./qemu/run-qemu.sh relay tests=1,2,9,10,13,14
```

## Results

Work in progress: end-to-end runs against the chip model are pending.
