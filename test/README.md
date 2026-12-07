# Simulation tests

These tests check the design by **simulation**: a simulator runs the
Verilog clock cycle by clock cycle, and test code drives the chip's pins and
checks what comes out. They are written in Python with
[cocotb](https://docs.cocotb.org/en/stable/), which runs alongside the
Verilog simulator (here **Icarus Verilog**) and lets Python **coroutines**
wait for clock edges, set inputs and read outputs. Tiny Tapeout's
`test` GitHub Action runs them on every push.

## Files

| File | What it is |
|------|------------|
| `tb.v` | the **testbench**: the Verilog top level that instantiates the chip (the **DUT**, *device under test*), makes the 48 MHz clock and models the USB wires as a shared bus: a driven level wins, otherwise a pull-up (the chip's `uio[2]` or the model's) gives 1, otherwise 0, as if the host pull-downs were always connected. It also counts clocks where the chip and the model drive a wire to opposite levels (**bus contention**) |
| `test.py` | the 23 tests |
| `usb_bus.py` | a bit-level model of the other end of the USB cable: it builds and parses packets with their PID, CRC5 or CRC16, NRZI encoding and bit stuffing, so a test can play a USB host or device |
| `pkt_buf_check.v` | a simulation-only checker: stops the simulation if the USB side or the SPI port ever takes a packet-buffer byte before it has been read from the SRAM (see docs/design.md, section 6); RTL only, not in the gate-level run |
| `sram_model.v` | a model of the SRAM macro (`macro/`), for both RTL and gate-level simulation; its header says why it replaces the vendor's model |
| `tb.gtkw` | a saved GTKWave view of the main signals |
| `requirements.txt` | Python packages (cocotb, pytest) |

## What the tests cover

| Area | Tests |
|------|-------|
| SPI and I2C register access, bursts, the DATA port | `test_register_interfaces`, `test_i2c_burst` |
| Host transactions: SETUP/OUT/IN, every handshake, timeouts, errors | `test_host_in_and_timeout`, `test_host_setup_handshakes`, `test_host_in_error_paths`, `test_host_response_errors`, `test_host_timeout_window` |
| Host SOF generation and the guard window before it | `test_host_sof`, `test_sof_guard`, `test_cmd_pending`, `test_cmd_pending_out` |
| Attach detection | `test_host_attach_detect` |
| Device mode: SETUP, OUT, IN, STALL, arming, tokens for other devices | `test_device_setup_out`, `test_device_in_and_control`, `test_device_setup_unarmed`, `test_device_foreign_token`, `test_device_token_hold_iso_idle` |
| Packet buffers: lengths 0-64, pointer wrap, both buffers, AUTO_SWAP | `test_buffer_lengths`, `test_device_buffer_lengths`, `test_double_buffer` |
| Isochronous transfers | `test_iso` |
| Wire-level details: token bit order, EOP shape, gaps between packets | `test_token_fields`, `test_eop_and_turnaround` |

## Running them

You need Python 3, Icarus Verilog (`iverilog`) and the Python packages:

```bash
pip install -r requirements.txt
```

Run every test (`-B` rebuilds the simulation from the current sources):

```bash
make -B
```

Run one test:

```bash
make -B COCOTB_TEST_FILTER=test_host_sof
```

The results are in `results.xml`, and the waveform (every signal over
time) in `tb.fst`.

## RTL and gate-level simulation

By default the tests run on the **RTL**, the Verilog in `src/`. They can
also run on the **gate-level netlist**: the list of standard cells and wires
the layout flow produced, the circuit that will actually be manufactured.
That catches problems synthesis or the flow can introduce, and
**X-propagation** problems that RTL simulation hides. A register that is
never reset starts as unknown (`X`) in both. But in RTL an `if` on an `X`
simply takes the `else` branch (**X-optimism**), while gate-level cells pass
the `X` on, so the gate-level run shows where it spreads.

The gate-level simulation gives every cell the same small delay; it does
not use the real delays from the layout. Whether the real delays fit in a
clock cycle is checked separately by static timing analysis (see
docs/design.md, section 7).

To run it, build the layout (Tiny Tapeout's local hardening guide), copy the
final netlist, which includes the power pins, and run with `GATES=yes`. The
standard cells' simulation models come from the PDK, so set `PDK_ROOT` to
the directory that holds `gf180mcuD` (the PDK the flow used):

```bash
cp ../runs/wokwi/final/pnl/tt_um_rhgndf_usb_hcd.pnl.v gate_level_netlist.v
make -B GATES=yes
```

The `gds` GitHub Action does the same after every layout build (its
`gl_test` job).

## Looking at waveforms

With GTKWave, using the saved view:

```bash
gtkwave tb.fst tb.gtkw
```

Or with Surfer:

```bash
surfer tb.fst
```

For a VCD file instead of FST, change `$dumpfile("tb.fst")` in `tb.v` to
`$dumpfile("tb.vcd")` and run `make -B FST=`.
