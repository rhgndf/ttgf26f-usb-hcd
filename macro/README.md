# gf180mcu_ocd_ip_sram__sram256x8m8wm1

Open Circuit Design's 3.3 V single-port SRAM for gf180mcu, 256 x 8,
301.30 x 224.93 um. It is GlobalFoundries' 5 V SRAM redrawn with 3.3 V
devices, the supply Tiny Tapeout's gf180mcu tiles run at. The design uses its
lower 128 bytes (`src/pkt_ram.v`).

Copied from https://github.com/RTimothyEdwards/gf180mcu_ocd_ip_sram at
d41c7447d34d0c298158094378c8268560941724, `cells/gf180mcu_ocd_ip_sram__sram256x8m8wm1/`
(Apache-2.0, see `LICENSE`). Simulation uses `test/sram_model.v` instead of
the vendor model, which is left out (see that file for why).

| file | used by |
| --- | --- |
| `.gds`, `.lef` | layout (`MACROS` in `src/config.json`) |
| `__blackbox_pp.v` | synthesis and lint |
| `__{tt_025C_3v30,ss_125C_3v00,ff_n40C_3v60}.lib` | timing |
| `.spice` | LVS |

The 256-byte macro was on the first wafer.space shuttle
(https://github.com/RTimothyEdwards/gf180mcu_ocd_sram_test, b63e370) and
reads back correctly at 3.3 V; it is also on Tiny Tapeout GF 0.3
(tt_um_essen).
