## How it works

This project is a **USB 1.1 full-speed controller**: a chip that lets a small
computer use USB without having a USB port of its own. It can be either end of
a USB cable:

* as a **USB host** (the role a PC plays) it talks to USB devices such as
  keyboards, flash drives or another microcontroller;
* as a **USB device** it makes the computer look like a USB gadget to a PC.

The computer that controls it, for example a microcontroller or a Linux
single-board computer, reads and writes 15 8-bit **registers** in the chip
over **SPI** or **I2C**, two common serial buses for connecting chips on a
board. The chip does everything that has to happen at USB speed; software
does the rest. The project's GitHub repository also has a Linux driver for
host mode (`sw/linux`) and notes on how the chip was designed, verified and
laid out (`docs/design.md`).

The design fills 2x2 Tiny Tapeout tiles on the GlobalFoundries **gf180mcu**
180 nm process, and needs a **48 MHz** clock.

### USB in a nutshell

A short primer, so the rest of this page makes sense. The terms in bold are
the ones used in the USB 2.0 specification and in "USB in a NutShell"
(beyondlogic.org), both good places to read further. In the specification,
chapter 7 covers the wires, chapter 8 packets and transactions, and chapter
9 descriptors, standard requests and enumeration. Full speed arrived with
USB 1.1; USB 2.0 kept it unchanged and is the current reference.

**Host and device.** USB is host-centred: the host starts every exchange
and a device only ever answers. To get data from a device the host keeps
asking it (it **polls** it).

**The wires.** Data travels on two wires, **D+** and **D-**, driven in
opposite directions (a **differential pair**). A receiver reads the pair as
one of three **line states**: **J** and **K**, the two differential states
(at full speed J is D+ high, D- low), and **SE0** (*single-ended zero*,
both wires low). An idle bus rests in J.

**Attach detection.** A full-speed device announces itself with a 1.5 kΩ
**pull-up resistor** from D+ to 3.3 V. The host has a 15 kΩ **pull-down**
on each wire, so with nothing plugged in both wires read low (SE0); when a
device is attached its pull-up wins and D+ reads high (J). A low-speed
device pulls up D- instead.

**Bits on the wire.** Full speed runs at 12 Mb/s. Bits are sent with **NRZI**
(*non-return-to-zero inverted*) encoding: a 0 is sent as a change between J
and K, a 1 as no change. There is no clock wire, so the receiver recovers
the sender's bit timing from those changes (**clock recovery**). To make
sure changes keep coming, the sender inserts a 0 after six 1s in a row
(**bit stuffing**), and the receiver takes it out again (*unstuffing*).

**Packets.** Every packet starts with a **SYNC** pattern that the receiver
locks onto, then a **PID** (*packet identifier*: 4 bits of packet type plus
an inverted copy as a check), then the contents and a **CRC** (*cyclic
redundancy check*, a checksum: 5 bits on tokens, 16 bits on data). It ends
with an **EOP** (*end of packet*: SE0 for two bit times, then J). There are
three kinds of packet:

* **token** packets, sent by the host, say what happens next: **SETUP**,
  **OUT** (host to device), **IN** (device to host) or **SOF** (see frames
  below). SETUP, OUT and IN carry a 7-bit device **address** and a 4-bit
  **endpoint** number (an SOF carries the frame number instead). An
  endpoint is one data channel inside a device; endpoint 0 (EP0), the
  **control endpoint**, exists on every device;
* **data** packets, **DATA0** and **DATA1**, carry the payload (up to 64
  bytes in this chip);
* **handshake** packets answer: **ACK** (received correctly), **NAK** (not
  ready, try again later) or **STALL** (error or unsupported request). They
  are just SYNC, PID and EOP, with no contents and no CRC.

**Transactions.** One exchange is a **transaction**: a token, usually a data
packet, then a handshake. In an IN transaction, for example, the host sends
an IN token, the device answers with a data packet (or NAK), and the host
answers that with ACK. A reply must start within a few bit times
(**turnaround**); a host that hears nothing for 16-18 bit times gives up and
the transaction **times out**.

**Data toggles.** Successive data packets on an endpoint alternate between
DATA0 and DATA1 (the **data toggle**). If an ACK is lost, the sender sends
the same packet again with the same toggle, and the receiver can tell it is
a repeat and drop it.

**Frames.** The host divides time into 1 ms **frames** and starts each one
with an **SOF** (*start of frame*) token carrying an 11-bit frame number.
SOFs also keep devices awake: a device that sees no traffic for 3 ms goes
into **suspend**.

**Transfers.** Software works in **transfers** made of one or more
transactions. **Control** transfers (on EP0) configure the device: a SETUP
stage, an optional data stage and a status stage. **Bulk** transfers move
large amounts of data whenever the bus is free, **interrupt** transfers
poll small amounts at a fixed interval, and **isochronous** transfers stream
time-critical data (audio, for example) without handshakes or retries. When
a device is plugged in, the host **enumerates** it: it reads the device's
**descriptors** (data structures that describe it) and gives it an address.

### What the hardware does, and what software does

The chip does the work that has to happen within microseconds, in hardware:

* receive: sample the line 4 times per bit, recover the bit timing, decode
  NRZI, remove stuffed bits, find SYNC and EOP, check the PID and CRC;
* transmit: the reverse, plus generating CRC5/CRC16;
* generate tokens and handshakes, and time out a missing reply;
* send an SOF every 1 ms (host);
* match the address and endpoint of incoming tokens (device);
* detect attach, detach and bus reset.

Software on the controlling processor does everything else, on a millisecond
scale: enumeration, keeping track of data toggles, retrying NAKed
transactions, deciding which transaction runs next and splitting transfers
into packets. Each command to the chip runs **one transaction**. This is a
similar split to the MAX3421E, a commercial SPI USB controller. The register
map suits Linux's **regmap** API, the kernel's helper for chips that are
driven through registers: 8-bit registers and values, auto-incrementing
bursts, and one non-incrementing **FIFO** port (*first in, first out*: a
single address that streams the packet buffer). So the Linux **host
controller driver** (**HCD**) in `sw/linux` is a thin layer on top. A
device-side driver (a **UDC**, *USB device controller* driver) could be
too, but none exists yet.

### Inside the chip

```
           +------------------------ tt_um_rhgndf_usb_hcd -------------------------+
           |                                                                       |
SPI <----->| spi_slave --+                                                         |
           |             +--> usb_regs  <------>  usb_sie  <------>  usb_fs_phy   |<--> D+
I2C <----->| i2c_slave --+    registers,          packets, CRC,      bits: NRZI,  |<--> D-
           |                  packet buffer       transactions,      stuffing,    |
           |                  (SRAM macro),       SOF timer          sampling     |
INT <------|----------------- interrupts                                          |
           +-----------------------------------------------------------------------+
```

* **`spi_slave`, `i2c_slave`** turn SPI and I2C bus traffic into register
  reads and writes (an address, data and a one-clock read or write pulse,
  a **strobe**). Both are always active and see the same registers. Use
  one at a time: while SPI `CS_N` is low, I2C writes are dropped and I2C
  reads return the register SPI is addressing.
* **`usb_regs`** is the **register file**: the 15 registers, the interrupt
  logic and two 64-byte **packet buffers**. The buffers live in an **SRAM
  macro**, a ready-made memory block placed on the chip as one piece. It is
  much denser than the same memory built from flip-flops. It is Open Circuit
  Design's 3.3 V `gf180mcu_ocd_ip_sram__sram256x8m8wm1` (256 x 8 bits,
  Apache-2.0), of which 128 bytes are used. The SRAM is **single-port**: one
  read or one write per clock cycle. So `usb_regs` takes turns
  (**arbitrates**) between the USB side and the SPI/I2C side, and reads each
  side's next byte ahead of time.
* **`usb_sie`**, the **SIE** (*serial interface engine*), works in bytes. It
  builds and parses packets and computes CRCs one bit per clock. Its
  **finite state machine** (FSM) runs transactions. It also holds the SOF
  timer, the response timeout and the line-state monitor.
* **`usb_fs_phy`**, the **PHY** (*physical layer*), works in bits: NRZI,
  bit stuffing, SYNC and EOP, and the 4x oversampling receiver with clock
  recovery. It talks to the SIE over **UTMI** (*USB 2.0 Transceiver
  Macrocell Interface*), a standard byte-wide SIE-to-PHY interface. It is
  ultraembedded's open-source `core_usb_fs_phy` (LGPL-2.1,
  github.com/ultraembedded/core_usb_fs_phy at
  68a63ff937e58e90f4f534b9c6705c649d545136).

### Clock and reset

The clock must be **48 MHz**, 4 times the 12 Mb/s bit rate, so the receiver
can take 4 samples per bit and re-centre itself on every line transition.
In host mode it needs ±0.05 % (500 ppm) accuracy, the USB 2.0 tolerance
for hosts; it also sets the SOF period, which must be 1.000 ms ± 0.5 µs.
Device mode alone tolerates ±0.25 %. A crystal oscillator meets both; an
RC oscillator does not.

None of the inputs are timed to that clock: SPI, I2C and the USB lines can
change at any moment (they are **asynchronous inputs**). A flip-flop that
samples a signal just as it changes can briefly hold an in-between value
(**metastability**). So each SPI, I2C and USB line first passes through a
**synchroniser**, two flip-flops in a row, before any logic uses it.
(`VBUS` is only read through `STATUS`; tie the I2C address pins `ui[5:4]`
to fixed levels.) SPI `SCK` and I2C `SCL` are sampled like this too, not
used as clocks: the chip finds their edges by comparing samples. Each `SCK`
half-period must last at least six clock cycles, because between a rising
and the next falling edge the chip has to fetch the next byte to send (for
`DATA`, from the SRAM). So `SCK` may be at most 1/12 of the clock, 4 MHz.

`rst_n` is the active-low reset (Tiny Tapeout's standard reset pin). Hold it
low for a few clock cycles while the clock runs. It is synchronised
internally, so the chip enters and leaves reset two clock cycles after
`rst_n` changes. Every register resets to 0 unless noted.

### USB pins and roles

Tiny Tapeout names its pins `ui` (inputs), `uo` (outputs) and `uio`
(bidirectional). D+ and D- connect straight to two bidirectional pins
(`uio[0]`, `uio[1]`). These are ordinary 3.3 V digital I/O pads, not a USB
**transceiver**: the chip reads D+ and D- as two separate logic inputs and
has no **differential receiver**. Three more pins switch the pull-up and
pull-down resistors, so software chooses the role and one board works as
host or device. A pin that is **Hi-Z** (*high impedance*) is not driven at
all, as if it were disconnected:

| Pin | Host mode (`CTRL.HOST=1`) | Device mode (`CTRL.HOST=0`) |
|-----|---------------------------|------------------------------|
| `uio[2]` PULLUP | Hi-Z | drives 1 when `CTRL.PULLUP=1` (connect), else Hi-Z (disconnect). Wire 1.5 kΩ to D+. |
| `uio[3]` PULLDOWN_DP | drives 0: enables the D+ 15 kΩ host pull-down | Hi-Z |
| `uio[6]` PULLDOWN_DM | drives 0: enables the D- 15 kΩ host pull-down | Hi-Z |

Attach, detach and speed are read from the line state (`STATUS.DP`,
`STATUS.DM`) and an SE0 timer (`STATUS.SE0_LONG`, set once SE0 has lasted
at least 2.67 µs). In host mode `SE0_LONG=0` means a device is attached, and
the idle state tells its speed: `DP=1` full speed, `DM=1` low speed. Low
speed is detected but not supported. In device mode `SE0_LONG=1` means the
host is driving a **bus reset** (a long SE0). Every change of `SE0_LONG`
raises `IRQ.LINE`.

For debugging, `uo[3]` and `uo[2]` mirror the synchronised D+ and D-, and
`uo[4]` is high while the chip transmits a packet, which makes a handy
logic-analyser trigger.

### Register map

Only the low 4 address bits are decoded, so addresses 0x10-0x7F repeat
(**alias**) 0x00-0x0F. Unlisted registers read 0. Every register resets to
0 unless noted. Access: **R** read-only, **RW** read/write, **R/W1C** read,
and write 1 to a bit to clear it (*write-one-to-clear*; writing 0 leaves it
alone). `[n]` is bit n, `[m:n]` bits m down to n.

| Addr | Name | Access | Bits |
|------|------|--------|------|
| 0x0 | `ID` | R | constant `0x5B` |
| 0x1 | `CTRL` | RW | [0] `HOST` 1=host, 0=device · [1] `PULLUP` device connect · [2] `SOF_EN` host SOF generation · [3] `FORCE_SE0` drive SE0 (host bus reset) · [4] `FORCE_K` drive K (resume / remote wakeup) · [5] `VBUS_EN` drives `uo[1]` |
| 0x2 | `STATUS` | R | [0] `DM` · [1] `DP` (synchronised line state) · [2] `SE0_LONG` · [3] `BUSY` · [4] `VBUS` (`ui[6]`) |
| 0x3 | `IRQ` | R/W1C | [0] `DONE` · [1] `SOF` · [2] `LINE` · [3] `NAK` |
| 0x4 | `IRQ_EN` | RW | same bits as `IRQ`; `uo[0]` INT = OR of (`IRQ` & `IRQ_EN`), active high |
| 0x5 | `ADDR` | RW | [6:0] host: target device address; device: own address |
| 0x6 | `CMD` | RW | [3:0] `EP` · [5:4] `OP` · [6] `DATA1` toggle to send (host OUT, device IN; ignored otherwise) · [7] `ANY` — writing starts an operation, see below |
| 0x7 | `RESULT` | R | [3:0] `PID` · [6:4] `ERR` · [7] `RX_DATA1` |
| 0x8 | `TOKEN` | R | device: last token addressed to us: [3:0] EP · [7:4] PID. Frozen while `IRQ.DONE` is set |
| 0x9 | `LEN` | RW | [6:0] packet length of buffer `HBUF`: write 0-64 (more is undefined); after an overlong device-mode OUT it reads up to 124. Writing resets the SPI/I2C pointer to 0 |
| 0xA | `DATA` | RW | port into buffer `HBUF`: accesses `buf[ptr]`, then `ptr = (ptr+1) mod 64`. In an SPI/I2C burst the register address stays at `DATA` while `ptr` advances, so a burst streams the buffer |
| 0xB | `FRAME_L` | R | frame number [7:0]: host: last SOF sent; device: last SOF received |
| 0xC | `FRAME_H` | R | [2:0] frame number [10:8] |
| 0xD | `BUF` | RW | [1] `SBUF` buffer used by the USB side · [2] `AUTO_SWAP` · [3] `ISO` isochronous mode |
| 0xE | `HBUF` | RW | [0] buffer that SPI/I2C reach through `LEN` / `DATA`. Writing resets the SPI/I2C pointer to 0 |

**Packet buffers.** There are two 64-byte buffers, each with its own `LEN`.
Two bits pick which is which: `SBUF` (*S* for the SIE, the USB side) and
`HBUF` (*H* for the controlling processor's side, not the USB host). USB
transfers send `LEN(SBUF)` bytes from buffer `SBUF`, and received data
lands in buffer `SBUF` (with `LEN(SBUF)` set to the byte count). `LEN` and
`DATA` access buffer `HBUF`; the SPI/I2C pointer resets to 0 on writes to
`LEN` or `HBUF`, and when a received packet's length is written to the
buffer `HBUF` selects. So the USB side can work on one buffer while software
reads or writes the other, and one packet can be moved over SPI/I2C while
the next is on the wire (**double buffering**, or *ping-pong* buffers). With
`AUTO_SWAP=1` hardware toggles `SBUF` after every completed operation that
moved data (`RESULT.ERR=0` and `RESULT.PID` not NAK/STALL). With one buffer
just leave `SBUF=HBUF=0`. A buffer holds packets up to 64 bytes, so an
endpoint's `wMaxPacketSize` (its maximum packet size, from its descriptor)
must be at most 64. A longer packet is an `OVERFLOW` error in host mode; in
device mode it is ACKed but cut to 64 bytes.

**Isochronous mode** (`BUF.ISO=1`): host: every OUT and IN is isochronous
(a SETUP still expects a handshake) — an OUT completes once its data packet
is sent (`RESULT=0x00`, no handshake expected) and received IN data is not
ACKed. Device: applies only to endpoint `CMD.EP`, the endpoint an operation
is armed for (see Device mode below) — received OUT data completes the
operation without a handshake and IN data completes it as soon as it is
sent. An IN or OUT to that endpoint while it is not armed for it gets no
handshake at all (no NAK).

**Interrupts.** `IRQ` bits are set by hardware and cleared by writing 1 (a
new event in the same clock cycle wins). The INT pin `uo[0]` is high while
any bit set in `IRQ` is also enabled in `IRQ_EN` (a **level-sensitive**
interrupt: it stays high until software clears the cause).

* `DONE`: an operation completed and `RESULT` is valid.
* `SOF`: host: SOF sent; device: SOF received (`FRAME` updated).
* `LINE`: `SE0_LONG` changed, or the idle line settled (~2.7 µs) in a
  different J/K state than last reported (attach, resume K, low-speed idle).
* `NAK`: device only, a token addressed to us was answered with NAK or
  STALL, or ignored (an unarmed SETUP, an unarmed isochronous endpoint).
  `TOKEN` names it unless `IRQ.DONE` is still set; useful to learn what the
  host is asking for.

PIDs: OUT=0x1, IN=0x9, SOF=0x5, SETUP=0xD, DATA0=0x3, DATA1=0xB, ACK=0x2,
NAK=0xA, STALL=0xE.

`RESULT.ERR` (host mode): 0 `OK`, 1 `TIMEOUT` (no response started within
~17 bit times of our EOP), 2 `BAD` (CRC, bit-stuff, PID-check or line error;
`PID`=0), 3 `OVERFLOW` (data packet longer than 64 bytes), 4 `UNEXPECTED`
(valid packet of the wrong type, e.g. DATA in reply to SETUP/OUT, ACK in
reply to IN, or a token; `PID` = the received PID). On every error the reply
is not ACKed and the buffer of a SETUP/OUT is left intact for a retry.

#### Host mode (`CTRL.HOST=1`)

Write `CMD` with `OP`: 0 `SETUP`, 1 `OUT`, 2 `IN` (3 is ignored) for
endpoint `EP` of device `ADDR`. `STATUS.BUSY` is set until the transaction
ends, then `IRQ.DONE` is raised. Writes to `CMD` while busy are ignored.

* `SETUP` / `OUT`: sends the token, then a data packet of `LEN` bytes from
  buffer `SBUF`: DATA0 for a SETUP (`CMD.DATA1` is ignored), DATA0 or DATA1
  per `CMD.DATA1` for an OUT. Then waits for the handshake. `RESULT.PID` =
  ACK / NAK / STALL.
* `IN`: sends the token and waits for the reply (`CMD.DATA1` is ignored:
  the device picks the toggle). A good DATA0/DATA1 packet is
  stored in the buffer (`LEN` = byte count, pointer reset) and ACKed;
  `RESULT.PID` is the received data PID — software checks it against the
  expected toggle (on a mismatch the data is a retransmission and must be
  discarded). NAK / STALL are reported in `RESULT.PID`. Bad or overlong
  packets are not ACKed.
* NAKs are not retried by hardware: re-issue the command.
* With `CTRL.SOF_EN=1` a SOF with an incrementing 11-bit frame number is sent
  every 48000 clocks (1 ms). A command issued in the last ~64 µs of a frame
  is queued and runs right after the SOF, so transactions never collide
  with SOFs.
* Attach and bus reset (all software-timed): after the attach, wait 100 ms
  (the **attach debounce**, while the plug settles), set `CTRL.FORCE_SE0`
  for at least 10 ms (USB asks root ports for 50 ms; 10-20 ms works with
  most devices), then clear it and set `SOF_EN` (SOFs are the keep-alive
  that prevents suspend). Wait another 10 ms (**reset recovery**) before
  the first SETUP.
  Host-initiated suspend/resume is not supported: resume needs a low-speed
  EOP right after the K, which `FORCE_K` cannot time; keep `SOF_EN=1`.

#### Device mode (`CTRL.HOST=0`)

In device mode software **arms** an operation in advance: it writes `CMD`
to say what the device should do with the next matching token (`EP` is the
endpoint it applies to). The device then answers tokens for address `ADDR`
on its own:

| `OP` | SETUP (any EP) | OUT to `EP` (any EP if `ANY`) | IN to `EP` | other OUT / IN |
|------|----------------|-------------------------------|------------|----------------|
| 0 `IDLE` | no handshake (host retries), `NAK` irq | NAK | NAK | NAK |
| 1 `RX` | accept, ACK | accept, ACK | NAK | NAK |
| 2 `TX` | accept, ACK (TX data discarded) | NAK | send `LEN` bytes as DATA0/1 per `CMD.DATA1` | NAK |
| 3 `STALL` | accept, ACK | STALL | STALL | NAK |

When an armed operation completes (a packet was accepted and ACKed, or the
host ACKed our IN data), hardware sets `CMD.OP=0`, fills `RESULT` (`PID` =
the token PID SETUP/OUT/IN, `RX_DATA1` = toggle of received data) and
`TOKEN`, sets `LEN` for received data and raises `IRQ.DONE`. `TOKEN` then
stays frozen until `IRQ.DONE` is cleared, so read it (e.g. for the endpoint
of an `ANY` receive) before clearing `DONE`. Corrupted packets are ignored
(no handshake, the host retries). An OUT data packet longer than 64 bytes is
still ACKed: only its first 64 bytes are stored and `LEN` reports the full
count (up to 124). Data toggles are software's job: if `RX_DATA1` is not the
expected toggle the packet is a retransmission whose ACK was lost — just
re-arm. If the host does not ACK our IN data the operation stays armed and
the same data is resent on the next IN. Isochronous endpoints: see `BUF.ISO`
above.

Typical EP0 control flow: arm `RX`; on SETUP, decode it; for an IN data
stage arm `TX` EP0 with chunks of `bMaxPacketSize0` bytes (the EP0 packet
size your device descriptor declares: 8, 16, 32 or 64), toggling DATA1,
DATA0, ...; status stage: after an IN data stage arm `RX` (the host sends a
zero-length OUT); after an OUT data stage or none, arm `TX` with `LEN=0` and
`DATA1`. Write `ADDR` only after the SET_ADDRESS status stage completed.
Unsupported request: arm `STALL` EP0. On `IRQ.LINE` with `SE0_LONG=1` (bus
reset) set `ADDR=0` and re-arm `RX`.

### Register interfaces (SPI and I2C)

On both buses the chip is the **target** (also called *peripheral*, or
*slave* in older documents and in the file names `spi_slave.v` and
`i2c_slave.v`); the processor that drives the clock is the **controller**
(*master*).

**SPI** (*Serial Peripheral Interface*), **mode 0** (clock idles low, data
is sampled on the rising edge of `SCK`), most significant bit first,
`SCK` up to 4 MHz. Pull `CS_N` (chip select, active low) low, send
`{RW, A[6:0]}` (RW=1 read), then data bytes. The address auto-increments
after each data byte, except at `DATA` (0xA), which stays put so a burst
streams the packet buffer. `COPI` and `CIPO` are the controller-out and
peripheral-out data lines (also known as MOSI and MISO); `CIPO` is only
driven while `CS_N` is low. Linux: `regmap` with `read_flag_mask = 0x80`.

**I2C** (*Inter-Integrated Circuit*), up to 1 MHz, 7-bit address
`0b10110 A1 A0` = 0x58-0x5B, with A1 and A0 set by `ui[5:4]`. It uses the
usual register-pointer protocol: write `[reg] [data...]`, or write `[reg]`
then send a **repeated START** and read. Same auto-increment rules as SPI.
Each START (or repeated START) that begins a write takes a new register
pointer. SDA is **open-drain**: the chip only ever pulls it low, and an
external pull-up resistor pulls it high. No **clock stretching** (the chip
never holds SCL low to make the controller wait). The controller must hold
SDA for at least 50 ns after SCL falls (the chip has no internal SDA hold
delay). The input filter only rejects glitches of about one clock cycle
(~20 ns), not the 50 ns **spike suppression** the I2C specification asks
for at 400 kHz and above, so keep the bus clean.

## How to test

Clock 48 MHz. Connect D+/D- of a USB connector to `uio[0]`/`uio[1]` through
22-33 Ω series resistors, 1.5 kΩ from `uio[2]` to D+, 15 kΩ from D+ to
`uio[3]` and 15 kΩ from D- to `uio[6]` (see External hardware for what
each one does).

Writing a register over SPI: pull `CS_N` low, send the address byte, then
the value, then raise `CS_N`; for example `0x01 0x02` writes `CTRL=0x02`.
For a read, set the address byte's top bit (`0x81` reads `CTRL`) and
clock out one more byte.

Device-mode smoke test (over SPI or I2C): write `CTRL=0x02` (device,
connect), `IRQ_EN=0x05` (`DONE` and `LINE`; `SOF` would fire every
millisecond), `CMD=0x10` (arm RX). Plug into a PC: you will see
`IRQ.LINE` (the PC's bus reset), then `IRQ.DONE` with `RESULT.PID=0xD`
(SETUP) and an 8-byte SETUP packet in the buffer (read `LEN`, then 8x
`DATA`). That packet is the PC's first enumeration request.

Host-mode smoke test: write `CTRL=0x21` (host, VBUS on), plug in a
full-speed device, wait for `IRQ.LINE` with `STATUS.SE0_LONG=0, DP=1`
(attached, full speed), wait 100 ms, set `CTRL=0x29` (bus reset) for 50 ms,
then `CTRL=0x25` (SOF on) and wait 10 ms. Write the 8-byte request
GET_DESCRIPTOR(device, 8), bytes `80 06 00 01 00 00 08 00`, to the buffer
(`LEN=8`, 8x `DATA`), `ADDR=0`, `CMD=0x00` (SETUP EP0) and expect
`RESULT.PID=ACK` (0x2). Then write `CMD=0x20` (IN EP0), repeating while
`RESULT.PID` is NAK (0xA); expect `RESULT.PID=DATA1` (0xB), then read `LEN`
and 8x `DATA`: the first 8 bytes of the device descriptor.

## External hardware

* A USB connector.
* 2x 22-33 Ω **series resistors**, one in D+ and one in D-, close to the
  chip. They match the pins' drive to the cable's impedance (90 Ω
  differential) and soften the edges.
* 1x 1.5 kΩ from `uio[2]` to D+: the device-mode pull-up that tells a
  host a full-speed device is attached.
* 2x 15 kΩ, from D+ to `uio[3]` and from D- to `uio[6]`: the host-mode
  pull-downs, switched in by driving those pins low.
* Host mode: a 5 V VBUS switch (a load switch that powers the attached
  device) controlled by `uo[1]` (VBUS_EN).
* Device mode: VBUS through a resistor divider to `ui[6]`, to sense that
  a host is present. Set `CTRL.PULLUP` only while `STATUS.VBUS=1`: USB
  forbids a device to pull D+ up while VBUS is off.
* An SPI or I2C controller, such as a microcontroller or a Linux board
  (I2C needs pull-up resistors on SCL and SDA).
