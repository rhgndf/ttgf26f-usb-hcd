# LibreLane's default PDN, plus vias from the Metal4 stripes down to the
# SRAM macro's power pins: Metal3 pads along its edges (VDD and VSS
# alternating, ~3.5 um wide), which the 6 um stripes in config.json cross.
# Adapted from the wafer.space gf180mcu project template (pdn_3v3_sram.tcl,
# by mole99, Apache-2.0) as used by tt_um_essen on Tiny Tapeout GF 0.3.
source $::env(SCRIPTS_DIR)/openroad/common/pdn_cfg.tcl

define_pdn_grid \
    -macro \
    -cells gf180mcu_ocd_ip_sram__sram256x8m8wm1 \
    -name sram \
    -starts_with POWER \
    -halo "1.0 1.0"

add_pdn_connect \
    -grid sram \
    -layers "Metal4 Metal3"
