# Design notes

How this USB controller is built, from Verilog to a chip layout, written for
people who are new to chip design. The datasheet, [info.md](info.md),
describes what the chip does and how to use it; this page explains how it
works inside and why it is built the way it is.

Terms in **bold** are the standard names for things, so they are good search
terms if you want to read further. There is a short glossary and a reading
list at the end.

## 1. From Verilog to a chip

The design is written in Verilog at the **register-transfer level (RTL)**:
it describes **registers** (groups of **flip-flops**, which store a value
on each rising edge of the clock) and the **combinational logic** (gates
with no memory) that computes their next values. Everything in this chip
runs from one 48 MHz clock, so it is a **synchronous design** with a single
**clock domain**.

Turning RTL into a chip layout is called **hardening** (in Tiny Tapeout's
words) or the **RTL-to-GDS flow**. Here it is done by **LibreLane**
(formerly OpenLane 2), which runs open-source tools in sequence. Tiny
Tapeout's GitHub Action (`.github/workflows/gds.yaml`) runs it on every
push; the settings are in `src/config.json`. The main steps:

1. **Lint** (Verilator): checks the Verilog for likely mistakes.
2. **Logic synthesis** (Yosys, with ABC for logic optimisation): turns the
   RTL into a **netlist**, a list of **standard cells** and the wires
   between them. Standard cells are small pre-designed gates and flip-flops
   from the process's **standard cell library**.
3. **Floorplanning**: sets the die size (2x2 Tiny Tapeout tiles, 711.2 x
   325.36 µm), places the SRAM **macro** (a big pre-made block, see
   section 6), and lays out the **power distribution network (PDN)**: metal
   stripes that carry the supply (VDD) and ground (VSS) to every cell.
4. **Placement** (OpenROAD): first **global placement** spreads the cells
   out to keep connected cells close, then **detailed placement** puts each
   one on a legal spot in the cell rows.
5. **Clock tree synthesis (CTS)**: builds a tree of clock buffers so the
   clock reaches all 474 flip-flops and the SRAM at nearly the same time.
   The difference in arrival time is the **clock skew**.
6. **Timing repair** (OpenROAD's **resizer**): swaps cells for stronger or
   weaker versions (**gate sizing**) and inserts **buffers** to fix timing
   (section 7) and electrical limits.
7. **Routing**: **global routing** plans which regions each wire passes
   through, then **detailed routing** draws the actual metal shapes on the
   process's metal layers. **Antenna** repair adds protection diodes where a
   long wire could collect enough charge during manufacturing to damage a
   transistor's gate.
8. **Parasitic extraction (RCX)**: computes the resistance and capacitance
   (**parasitics**) of every routed wire, for accurate timing.
9. **Signoff** checks: **static timing analysis (STA)** with OpenSTA,
   **design rule checking (DRC)** with Magic (are all shapes manufacturable?)
   and **layout versus schematic (LVS)** with Netgen (does the layout
   implement exactly the netlist?).

The result is a **GDSII** file, the layout format foundries take. Tiny
Tapeout then runs its own **precheck** on it, and the gate-level test
simulates the final netlist (section 8).

The process is GlobalFoundries' 180 nm **gf180mcu** (variant D), through
its open-source **PDK** (*process design kit*: the cell libraries, rules and
models a design needs). The standard cells come from
`gf180mcu_fd_sc_mcu7t5v0`: **7-track** cells (7 routing tracks tall) built
from 5 V-capable transistors, which Tiny Tapeout runs at 3.3 V.

To run the flow on your own machine, see Tiny Tapeout's local hardening
guide; the results land in `runs/wokwi/`.

## 2. The design in numbers

From the final layout (`runs/wokwi/final/metrics.json`):

| | |
|---|---|
| Die | 711.2 x 325.36 µm (2x2 tiles) |
| SRAM macro | 301.30 x 224.93 µm, about 29 % of the die |
| Flip-flops | 474 |
| Logic gates | about 1,850 (plus 309 buffers added by timing repair) |
| Clock tree | 60 clock buffers and inverters |
| Standard-cell area | 83,500 µm², including about 5,000 µm² of tap and endcap cells; 68 % of the core used, counting the macro |
| Clock | 48 MHz (20.833 ns period) |

The **tap cells** (which tie the transistors' wells and substrate to the
supplies) and **endcaps** (at the ends of each row) are counted above. The
rest of the core is mostly **filler cells**, which keep the cell rows
continuous, plus the empty **halo** kept clear around the macro.

## 3. Architecture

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

| File | Block | What it does |
|------|-------|--------------|
| `src/project.v` | top level | pins, reset synchroniser, wiring |
| `src/spi_slave.v` | SPI port | SPI mode 0 to register reads/writes |
| `src/i2c_slave.v` | I2C port | I2C register-pointer protocol to register reads/writes |
| `src/usb_regs.v` | register file | registers, interrupts, packet buffer arbitration |
| `src/pkt_ram.v` | packet buffer | wrapper around the SRAM macro |
| `src/usb_sie.v` | SIE | packets, CRC, transaction state machine, SOF timer |
| `src/usb_fs_phy.v` | PHY | bit level; vendored from ultraembedded's `core_usb_fs_phy` |

**Receiving a packet.** The D+/D- inputs pass through synchronisers
(section 4) into the PHY. It takes 4 samples per bit and recovers the bit
timing. It then decodes NRZI, removes stuffed bits and finds the SYNC
pattern. It hands the SIE one byte at a time over **UTMI**, a standard
byte-wide SIE-to-PHY interface, with a *valid* strobe about every 32 clocks.
The SIE feeds each byte into its CRC **one bit per clock**. A
**bit-serial** CRC is far smaller than one that handles a whole byte in one
clock, and 8 clocks per byte is plenty. Received data bytes go to the
packet buffer through `usb_regs`. At the end of the packet the SIE checks
the PID, length and CRC. It then decides what the packet means (its
**transaction state machine**) and may queue a handshake to send back.

**Sending a packet.** Writing `CMD` (host mode) or a token arriving
(device mode) makes the state machine queue a packet (`tx_job`). The TX
side hands the PHY the PID byte, then data bytes read ahead from the
packet buffer, then the CRC. The PHY adds SYNC, bit stuffing, NRZI and EOP. The D+/D- outputs
and their output enable leave the chip straight from flip-flops
(**registered outputs**).

The PHY is **vendored**: a copy of an external open-source design, with a
header line recording where it came from. It is LGPL-2.1; the rest of the
project is Apache-2.0.

## 4. Asynchronous inputs and synchronisers

Every input pin can change at any time relative to the 48 MHz clock (they
are **asynchronous inputs**; passing a signal from one timing domain into
another is a **clock domain crossing**, or **CDC**). If a flip-flop samples
its input just as it changes, the flip-flop can hang between 0 and 1 for a
while (**metastability**). Logic that reads that in-between value can
misbehave, and different gates may even read it differently.

The standard cure is a **two-flop synchroniser**: two flip-flops in a row,
with nothing between them. The first may go metastable, but it almost
always settles within a clock cycle, before the second samples it. The
chance that it does not is tiny. It is usually expressed as a **mean time
between failures (MTBF)**, which here is far longer than the chip's
lifetime. The cost is two clocks of delay.

In this design:

* **SPI** `SCK`, `COPI` and `CS_N` each go through two flops
  (`spi_slave.v`). `SCK` is not used as a clock: the 48 MHz clock samples it
  and **edge detection** (comparing this sample with the last) finds its
  rising and falling edges. Each SCK half-period must last at least six
  clock cycles. Detecting the edges alone would need fewer; the six come
  from the read path. The synchroniser and edge detector see each edge 2-3
  clocks late, and between a rising edge and the next falling edge the
  chip must fetch the next byte to send (for `DATA`, refill it from the
  SRAM). Hence SCK <= 48 MHz / 12 = 4 MHz.
* **I2C** `SCL` and `SDA` are synchronised the same way and then pass a
  **majority filter** (of the last two samples and the filter's own
  previous output), which ignores a glitch of one clock cycle, about
  21 ns. The I2C standard asks Fast-mode receivers to suppress spikes up to
  50 ns (**spike suppression**, t<sub>SP</sub>), so keep the bus clean.
* **USB** D+ and D- are synchronised inside the PHY, which then
  **oversamples** them: 4 samples per bit at 12 Mb/s. The SIE's line-state
  monitor (`STATUS.DP/DM`, `SE0_LONG`) has its own two-flop synchroniser.

## 5. Reset

Tiny Tapeout's `rst_n` pin is also asynchronous, so it is synchronised too
(`project.v`): one flop `rst_s` samples it, then a second stage `rst_q`
drives each block's reset. The blocks therefore enter and leave reset two
clocks after `rst_n` changes. The textbook **reset synchroniser** asserts
reset at once and synchronises only its release; this one synchronises
both, so reset takes effect only while the clock runs.

Inside the blocks the flip-flops use **asynchronous reset** pins: the
standard cell `dffrnq` is a D flip-flop with an active-low reset input, RN.
The alternative, a **synchronous reset**, puts an AND gate in front of every
flip-flop's D input. Then the reset signal, fanned out to hundreds of
flip-flops, becomes part of every timing path. That fan-out goes through a
deep **buffer tree**, about 10-15 ns at the slow corner, and it was the
worst set of paths in the design. With asynchronous reset pins, the reset
net only has to meet **recovery** and **removal** checks: the setup and hold
of the reset pin's release against the clock. Because the release comes
from a flip-flop clocked by the same clock (**synchronous release**), static
timing analysis can check it like any other path.

The second stage is one flip-flop per block (SPI, I2C, registers, SIE),
marked `(* keep *)` so synthesis does not merge the identical copies. The
PHY gets its own reset flop as well. Each copy drives fewer pins, so its
buffer tree is shallower. Spreading a heavily loaded signal over copies like
this is called **register duplication**, and reduces **fanout** (the number
of inputs one output drives).

Further reading: Clifford Cummings' papers "Synchronous Resets? Asynchronous
Resets? I am so confused!" and "Clock Domain Crossing (CDC) Design &
Verification Techniques Using SystemVerilog" (SNUG conference papers, free
online).

## 6. The packet buffer: an SRAM macro

Two 64-byte buffers are 1,024 bits. Built from flip-flops, with a 128-way
read multiplexer, they were most of the design: that version needed 4x2
tiles. An **SRAM** (*static random-access memory*) stores a bit in about
six transistors instead of a flip-flop's twenty-odd. A ready-made SRAM
block, a **hard macro**, is laid out by hand and placed whole, so it is far
denser. With one, the design fits in 2x2 tiles.

The macro is Open Circuit Design's `gf180mcu_ocd_ip_sram__sram256x8m8wm1`
(256 words of 8 bits; this design uses 128). It is GlobalFoundries' 5 V SRAM
redrawn with 3.3 V transistors, the supply Tiny Tapeout's gf180mcu tiles
run at, and has worked on silicon. `macro/README.md` lists its files and
what each one is for.

A macro needs more than its Verilog. `src/config.json` (`MACROS`) gives the
flow its layout (GDS), its outline and pins for place and route (LEF), its
timing at each corner (Liberty `.lib`) and its transistor netlist for LVS
(SPICE). It also places the macro at a fixed spot in the lower left. The
macro has its own power pins: `src/pdn_cfg.tcl` connects them to the power
stripes that run over it.

**One access per clock.** The SRAM is **single-port** and **synchronous**:
on each clock edge it does one read or one write, and read data appears
after the edge. Both the USB side (the SIE) and the SPI/I2C side need the
buffer, so `usb_regs.v` **arbitrates**: an SIE write first, then an
SPI/I2C write, otherwise a read. The SIE takes at most one byte every 32
clocks and the SPI port at most one every 96 (8 SCK bits of 12 clocks), so
each side's next byte is read ahead of time into a register (`sie_q`,
`host_q`, a **prefetch**). If a pointer moves or the other side writes that
byte in the meantime, the prefetched byte is thrown away and read again.
The simulation-only checker `test/pkt_buf_check.v` stops the simulation if
the SIE or the SPI port ever takes a byte before its refill has finished
(in RTL simulation and the co-simulation).

## 7. Timing: making 48 MHz work

### Static timing analysis

A clocked design works if every signal reaches its destination flip-flop in
time. **Static timing analysis (STA)** checks this for every **timing
path** (from one flip-flop, through logic, to the next) without simulating
anything: it adds up the cell and wire delays along each path.

```
               launch flop         logic and wires          capture flop
 clock edge n   +-------+  clock-to-Q   +-------+              +-------+   clock edge n+1
 -------------->|>     Q|-------------->| gates |------------->|D      |<--------------
                +-------+               +-------+              +-------+
```

* **Setup check**: data launched at clock edge n must arrive at the capture
  flop a **setup time** before edge n+1. That is, clock-to-Q + logic + wire
  delay must not exceed the clock period minus the setup time and the
  **clock uncertainty** (a safety margin for clock jitter), adjusted for
  clock skew. The spare time is the **slack**: negative slack is a
  **violation**. The flow reports the **worst negative slack (WNS)** and the
  **total negative slack (TNS)**, the sum over all failing endpoints. A
  setup violation means the chip only works at a lower clock frequency.
* **Hold check**: the new data must not arrive *too soon*, before the
  capture flop has finished taking the old data (its **hold time**). Hold
  does not depend on the clock period, so a hold violation cannot be fixed
  by slowing the clock. It is fixed by adding delay (**hold buffers**).
  Tiny Tapeout requires hold to pass everywhere.
* **Recovery and removal**: the equivalent checks for an asynchronous reset
  pin's release (section 5).
* **Inputs and outputs**: Tiny Tapeout assumes the outside world uses 20 %
  of the clock period on each side of a pin (**input delay** and **output
  delay**, 4.17 ns here).
* **Slew, capacitance and fanout limits**: each signal's rise or fall time
  (**slew**, or **transition time**), the load on each output and the
  number of inputs it drives must stay within limits; the PDK's default
  limits in LibreLane are a 3 ns maximum transition and a fanout of 10.

### Corners

A chip's speed varies with manufacturing (**process**), supply
**voltage** and **temperature**: together, **PVT**. STA checks
combinations of extremes, called **corners**:

| Corner | Process | Voltage | Temperature | Speed |
|--------|---------|---------|-------------|-------|
| `tt_025C_3v30` | typical | 3.3 V | 25 °C | typical |
| `ss_125C_3v00` | slow transistors | 3.0 V | 125 °C | slowest |
| `ff_n40C_3v60` | fast transistors | 3.6 V | -40 °C | fastest |

Each also comes with minimum, nominal and maximum wire parasitics
(`min_`, `nom_`, `max_`), so nine corners in all. Setup is hardest at the
slow corner, hold at the fast one. Tiny Tapeout requires setup to pass at
the typical corners and hold at all of them. The flow also derates every
delay by 5 % (**on-chip variation**, OCV), because transistors in different
places on one die differ.

These 7-track cells are slow at the slow corner. A flip-flop's clock-to-Q
is about 3.7 ns there, a typical gate 1.5-2.5 ns and the setup time about
1.3 ns. The clock tree delays the clock by about 4 ns (its **insertion
delay**), but it delays the launching and the capturing flip-flop alike, so
only the difference between them (the skew) and the 5 % derate on it cost
time; the full 4 ns only counts on paths to and from pins. Out of 20.8 ns
that leaves room for only about seven or eight gates between two
flip-flops. At the typical corner everything is roughly twice as fast.

### What was done

The first gf180mcu layout passed the typical corner easily (+7 ns of slack)
but failed the slow one by 5.3 ns, with 464 ns of total negative slack. The
changes below are general techniques; each row names where it is used.

| Technique | What it means | Where in this design |
|-----------|---------------|----------------------|
| **Pipelining** (adding a register stage) | Cut a long path in two with a flip-flop. Costs a clock of **latency**, so check the protocol allows it. A control decision can be pipelined too: decide this clock, act on the next. | SPI/I2C register access and read data (`usb_regs.v`): SPI/I2C give at least 6 clocks. Receiver blanking, the USB line outputs, the SPI/I2C port select. `tx_job` queues a packet and the TX side loads it a clock later. |
| **Precomputation** | Compute a result a clock early, when its inputs are already stable, and store it in a flip-flop. | Packet checks (CRC, address, endpoint): their inputs settle while the CRC finishes, a clock or more before they are read (`usb_sie.v`). The SOF guard-window compare. |
| **Register duplication** | Copies of a heavily used register, each driving fewer loads. | The `CTRL.HOST` and `SOF_EN` bits (a copy inside the SIE); one reset flop per block. |
| **Asynchronous reset** | Takes the reset tree out of the data paths (section 5). | All blocks. |
| **Logic restructuring** | Rewrite logic so the slow parts (adders, wide compares) are not on the critical path. | Packet-buffer "kill" logic in `usb_regs.v`, checked equivalent to the original with Yosys' formal **equivalence checking**. |

Flow settings in `src/config.json`:

* `CLOCK_PERIOD` 20.833 ns, the real 48 MHz (Tiny Tapeout's default is 20).
* `RUN_POST_GRT_RESIZER_TIMING` and `RUN_POST_GRT_DESIGN_REPAIR`: repair
  timing and slew once more after global routing, when wire lengths are
  better known.
* `PL_RESIZER_SETUP_SLACK_MARGIN` and `GRT_RESIZER_SETUP_SLACK_MARGIN`
  2.5 ns: the resizer aims for 2.5 ns of setup slack instead of zero.
  During repair it can only estimate the wires' parasitics, and at the slow
  corner with maximum parasitics those estimates were a few nanoseconds
  optimistic: after global routing the resizer reported +0.2 ns of worst
  slack, and the same design measured -3.1 ns after detailed routing and
  extraction. The margin covers that gap.

Tried and dropped: forbidding the resizer's slow **delay cells** (`dly*`),
which it had also used as ordinary buffers in the reset tree, but which it
needs on the input pins to meet hold; other placement densities and
timing-driven placement; other synthesis strategies; larger slew-repair
margins (which crashed the repair step).

Small changes, even to unrelated logic or a flow setting, moved the
slow-corner slack by 1-4 ns, because placement comes out differently. So
one experiment says little: compare several, and watch total negative
slack rather than only the worst path.

### Result

| Corner | Setup slack | Hold slack |
|--------|-------------|------------|
| typical (all parasitics) | +8.8 ns | met |
| fast | +11.9 ns | met |
| slow, nominal / minimum parasitics | +0.07 / +0.73 ns | met |
| slow, maximum parasitics | -0.73 ns on 2 endpoints | met |

DRC, LVS and antenna checks are clean. The 3 ns transition limit is
exceeded on 316 nets at the slow corner with maximum parasitics (169 and
112 with nominal and minimum): these cells, at 3.0 V and 125 °C, switch
more slowly than 3 ns by themselves even with a light load. It is also
exceeded on 9-16 nets at the typical and fast corners. 2-5 nets exceed the
capacitance limit and 27 the fanout limit at every corner. The cells'
timing tables extend to 15.6 ns, so setup and hold already account for
those slow edges. LibreLane reports these violations, but as Tiny Tapeout
configures it, it does not fail the run on them.

## 8. Verification

The design is tested at several levels, from fast to realistic:

1. **RTL simulation** (`test/`): 23 tests in Python with **cocotb**, run
   on the Icarus Verilog simulator. `test/usb_bus.py` models a USB host or
   device on the other end of the cable, bit by bit. The tests cover both
   roles, every handshake, error paths, timing windows and both buffers.
   See `test/README.md`.
2. **Gate-level simulation (GL)**: the same tests run on the final netlist
   from the layout flow, the actual standard cells. This catches mistakes
   synthesis or the flow can introduce, and **X-propagation** problems that
   RTL simulation hides. In RTL an `if` on an unknown value (`X`, for
   example from a register that was never reset) simply takes the `else`
   branch (**X-optimism**); gate-level cells pass the `X` on. It runs in CI
   after hardening.
3. **Co-simulation** (`sw/cosim/`): Verilator compiles the RTL to fast C++.
   Two copies of the chip, a host and a device running small firmware, talk
   over a simulated cable for millions of clock cycles.
4. **Linux** (`sw/linux/`): a real Linux USB host driver runs in a QEMU
   virtual machine, its SPI traffic served by the co-simulation, and Linux's
   own USB test suite exercises the whole stack.
5. **Signoff and precheck**: STA, DRC, LVS and Tiny Tapeout's precheck on
   the layout (section 1).

## 9. Glossary

| Term | Meaning |
|------|---------|
| ASIC | *Application-specific integrated circuit*: a custom chip, as opposed to an FPGA |
| Buffer | A cell that copies its input, used to drive heavy loads or add delay |
| Clock skew | Difference in when the clock edge arrives at two flip-flops |
| Clock-to-Q | Delay from a flip-flop's clock edge to its output changing |
| Corner | One combination of process, voltage, temperature and parasitics that timing is checked at |
| Critical path | The slowest timing path, the one that sets the maximum clock frequency |
| Fanout | How many inputs one output drives |
| Flip-flop | A 1-bit memory that takes its input on a clock edge |
| GDSII | The file format for chip layouts |
| Hardening | Tiny Tapeout's word for turning RTL into a layout |
| Hard macro | A pre-made, already laid-out block placed whole (here the SRAM) |
| Latency | How many clock cycles a result takes |
| LEF | *Library Exchange Format*: a cell's or macro's outline and pins, for place and route |
| Liberty (`.lib`) | A cell's timing and power tables at one corner |
| Metastability | A flip-flop stuck between 0 and 1 after sampling a changing input |
| Netlist | A list of cells and the wires connecting them |
| PDK | *Process design kit*: a foundry's cells, rules and models |
| PDN | *Power distribution network*: the metal grid carrying the supplies |
| RTL | *Register-transfer level*: describing logic as registers and the logic between them |
| Slack | Time to spare on a timing path; negative means it fails |
| Slew | A signal's rise or fall time |
| Standard cell | A small pre-designed gate or flip-flop from the PDK's library |
| STA | *Static timing analysis*: checking every timing path without simulation |
| Synchroniser | Two flip-flops in a row that safely bring an asynchronous signal into a clock domain |
| Tile | Tiny Tapeout's unit of chip area (about 340 x 160 µm on gf180mcu) |

## 10. Further reading

* Tiny Tapeout (tinytapeout.com): the digital design lessons, the FAQ and
  the local hardening guide.
* LibreLane (librelane.readthedocs.io) and OpenROAD
  (openroad.readthedocs.io) documentation: the flow's steps and every
  setting in `src/config.json`.
* GF180MCU PDK documentation (gf180mcu-pdk.readthedocs.io).
* *Static Timing Analysis for Nanometer Designs* (J. Bhasker and R. Chadha)
  for STA in depth.
* Clifford Cummings' SNUG papers on clock domain crossing and resets
  (section 5).
* cocotb (docs.cocotb.org) and Verilator (verilator.org) for verification.
* For USB itself: "USB in a NutShell" (beyondlogic.org) and the USB 2.0
  specification (usb.org): chapter 7 (wires), 8 (packets and transactions)
  and 9 (descriptors, requests, enumeration).
