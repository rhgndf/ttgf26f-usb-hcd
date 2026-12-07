![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# USB full-speed host/device controller

A USB 1.1 **full-speed** (12 Mb/s) controller chip for
[Tiny Tapeout](https://tinytapeout.com), on the GlobalFoundries **gf180mcu**
180 nm process. It lets a microcontroller or a Linux board that has no USB
port of its own act as a **USB host** (talking to keyboards, flash drives,
other gadgets) or as a **USB device** (looking like a gadget to a PC). The
controlling processor reads and writes the chip's registers over **SPI** or
**I2C**.

The chip does the parts of USB that have to happen within microseconds:
bit timing, encoding, packets, checksums and handshakes. Software does the
rest, one USB transaction per command. A Linux host driver is included and
has been tested against the chip's design in simulation.

## Documentation

| Read this | For |
|-----------|-----|
| [docs/info.md](docs/info.md) | the **datasheet**: a short USB primer, pins, registers, how to program it, how to test it, what to connect |
| [docs/design.md](docs/design.md) | **design notes** for chip-design beginners: how the design goes from Verilog to a layout, the architecture, synchronisers and reset, the SRAM macro, timing analysis and how 48 MHz was met, verification, a glossary |
| [test/README.md](test/README.md) | the simulation tests (cocotb), RTL and gate level |
| [sw/cosim/README.md](sw/cosim/README.md) | co-simulation of two chips (host and device) with Verilator |
| [sw/linux/README.md](sw/linux/README.md) | the Linux host controller driver and its QEMU test rig |
| [macro/README.md](macro/README.md) | the SRAM macro used for the packet buffer, and its files |

## Repository layout

| Path | Contents |
|------|----------|
| `src/` | the design in Verilog (RTL), and `config.json`, the settings for the layout flow |
| `test/` | cocotb testbench: `test.py` (the tests), `usb_bus.py` (a USB bus model), `tb.v` |
| `macro/` | the SRAM hard macro: layout, timing and simulation files |
| `sw/cosim/` | Verilator co-simulation: two chips on one cable, device firmware, a self-test |
| `sw/linux/` | Linux driver (`ttusb-hcd.c`) and QEMU scripts |
| `docs/` | datasheet and design notes |
| `info.yaml` | Tiny Tapeout project description: pins, clock, tile size, source files |
| `scripts/area.sh` | quick standard-cell area estimate with Yosys |

## Quick start

Run the simulation tests (needs Python, cocotb and Icarus Verilog, see
[test/README.md](test/README.md)):

```bash
cd test && make -B
```

Run the two-chip co-simulation self-test (needs Verilator 5):

```bash
make -C sw/cosim selftest
```

Build the layout yourself: follow Tiny Tapeout's local hardening guide
(tinytapeout.com, "Guides"). The same flow runs on GitHub Actions on every
push (the `gds` badge above), followed by Tiny Tapeout's precheck and a
gate-level simulation.

## Status

On the gf180mcu layout, timing is met at the typical corner with 8.8 ns of
slack at 48 MHz, and hold is met at every corner. DRC, LVS and the Tiny
Tapeout precheck pass. At the slow corner (125 °C, 3.0 V) two paths miss by
up to 0.73 ns with maximum wire parasitics (see
[docs/design.md](docs/design.md), section 7). In practice only a chip from
the slow end of the process, running hot at 125 °C and 3.0 V, might fail at
48 MHz; a typical chip at room temperature and 3.3 V has 8.8 ns to spare.

There is no silicon yet. The design is tested in RTL and gate-level
simulation, in a two-chip co-simulation, and with the Linux driver running
Linux's own USB test suite in QEMU.

The branch `sky130` holds the earlier version for the SkyWater sky130
process, whose packet buffer is a 32 x 32-bit register file (`rf_top`)
instead of the SRAM macro.

## Licences

The project is Apache-2.0 ([LICENSE](LICENSE)). Two parts come from
elsewhere:

* `src/usb_fs_phy.v`: ultraembedded's
  [core_usb_fs_phy](https://github.com/ultraembedded/core_usb_fs_phy),
  LGPL-2.1.
* `macro/gf180mcu_ocd_ip_sram__sram256x8m8wm1/`: Open Circuit Design's
  [gf180mcu_ocd_ip_sram](https://github.com/RTimothyEdwards/gf180mcu_ocd_ip_sram),
  Apache-2.0 ([macro/LICENSE](macro/LICENSE)).

## About Tiny Tapeout

Tiny Tapeout is an educational project that makes it easier and cheaper
than ever to get digital and analog designs manufactured on a real chip.
Many projects share one chip, each in a few **tiles**. To learn more and
get started, visit https://tinytapeout.com.

- [FAQ](https://tinytapeout.com/faq/)
- [Digital design lessons](https://tinytapeout.com/digital_design/)
- [Learn how semiconductors work](https://tinytapeout.com/siliwiz/)
- [Join the community](https://tinytapeout.com/discord)
- [Build your design locally](https://www.tinytapeout.com/guides/local-hardening/)
