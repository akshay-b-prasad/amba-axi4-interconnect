# =============================================================================
# Xilinx Timing Constraints — AXI4 Interconnect
# Target: Xilinx UltraScale+ (e.g., xczu7ev on ZCU104)
# Target frequency: 250 MHz (4 ns period)
# =============================================================================

# ── Primary clock ─────────────────────────────────────────────────────────────
# Adjust port name to match your board's clock input
create_clock -period 4.000 -name aclk -waveform {0.000 2.000} [get_ports aclk]

# ── Clock uncertainty (set-up and hold jitter budget) ─────────────────────────
set_clock_uncertainty -setup 0.100 [get_clocks aclk]
set_clock_uncertainty -hold  0.050 [get_clocks aclk]

# ── Input / output delays relative to aclk ───────────────────────────────────
# These are placeholders; replace with actual board-level timing analysis.
# Assumes all I/O registered at the boundary with 1 ns PCB delay.
set_input_delay  -clock aclk -max 1.000 [all_inputs]
set_input_delay  -clock aclk -min 0.100 [all_inputs]
set_output_delay -clock aclk -max 1.000 [all_outputs]
set_output_delay -clock aclk -min 0.100 [all_outputs]

# ── False paths ───────────────────────────────────────────────────────────────
# Active-low reset is asserted asynchronously and de-asserted synchronously;
# no timing path needs to be analysed for reset assertion.
set_false_path -from [get_ports aresetn]

# ── BRAM inference guidance ───────────────────────────────────────────────────
# Vivado will infer UltraRAM or Block RAM for sync_sram instances.
# Uncomment to force Block RAM (useful if UltraRAM cannot meet timing):
# set_property RAM_STYLE BLOCK [get_cells -hierarchical -filter {NAME =~ *u_sram/mem*}]

# ── Multicycle paths (none required for this design) ─────────────────────────
# All paths are single-cycle by design.

# ── Bitstream settings (Xilinx-specific) ─────────────────────────────────────
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property CONFIG_VOLTAGE         1.8      [current_design]
set_property CFGBVS                 GND      [current_design]
