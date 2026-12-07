# SRAM macro: gf180mcu_ocd_ip_sram__sram256x8m8wm1

The packet buffer is a **static RAM (SRAM)** block: 256 words of 8 bits,
301.30 x 224.93 µm. The design uses its lower 128 bytes as two 64-byte
buffers (`src/pkt_ram.v`). Why an SRAM and how the design shares it between
the USB and SPI/I2C sides is in [docs/design.md](../docs/design.md),
section 6.

It is a **hard macro**: a block that was designed and laid out in advance,
down to the transistors, and is placed on the chip whole. The layout flow
does not synthesise or rearrange anything inside it; it only places it,
connects power to it and routes signals to its pins. That makes it far
denser than the same memory built from standard-cell flip-flops.

It is Open Circuit Design's 3.3 V version of GlobalFoundries' 5 V SRAM for
gf180mcu, redrawn with 3.3 V transistors because Tiny Tapeout's gf180mcu
tiles run at 3.3 V. The 256-byte macro was on the first wafer.space shuttle
(https://github.com/RTimothyEdwards/gf180mcu_ocd_sram_test, b63e370) and
reads back correctly at 3.3 V; it is also on Tiny Tapeout GF 0.3
(tt_um_essen).

Copied from https://github.com/RTimothyEdwards/gf180mcu_ocd_ip_sram at
d41c7447d34d0c298158094378c8268560941724,
`cells/gf180mcu_ocd_ip_sram__sram256x8m8wm1/` (Apache-2.0, see `LICENSE`).

## The files

A macro comes as several views of the same block, one for each tool that
needs it. `src/config.json` (`MACROS`) tells the layout flow where each one
is.

| File | Format | What it describes | Used by |
| --- | --- | --- | --- |
| `.gds` | **GDSII** | the full layout: every shape on every layer | the final chip layout, DRC |
| `.lef` | **LEF** (*Library Exchange Format*) | an abstract: outline, pin positions and the areas wires must avoid (**obstructions**) | placement and routing |
| `__blackbox_pp.v` | Verilog | the ports only, no contents (a **black box**), with power pins (`pp`) | synthesis and lint |
| `__{tt_025C_3v30,ss_125C_3v00,ff_n40C_3v60}.lib` | **Liberty** | timing at each corner: clock-to-output delay, setup and hold of the inputs, pin capacitances | static timing analysis |
| `.spice` | **SPICE** netlist | the transistors and how they connect | LVS (checking the layout matches the netlist) |

The three `.lib` files are the typical, slow and fast **corners**
(process, voltage and temperature, see docs/design.md section 7). Power
comes from the chip's power grid: `src/pdn_cfg.tcl` connects the macro's
power pins, Metal3 pads along its edges, to the Metal4 power stripes that
run over it.

## Simulation

There is no vendor simulation model here. Simulation uses
`test/sram_model.v` instead: a behavioural model of the macro written for
this project, whose header explains why the vendor's model does not suit
the gate-level test.
