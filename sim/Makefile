# =============================================================================
# AXI4 Interconnect Simulation Makefile
# Supports: Icarus Verilog (iverilog), ModelSim/Questa, Xcelium (xrun)
# =============================================================================

# ── Simulator selection ───────────────────────────────────────────────────────
# Override on the command line: make SIM=modelsim
SIM ?= iverilog

# ── Source files ──────────────────────────────────────────────────────────────
RTL_DIR := ../rtl
TB_DIR  := ../tb

# Order matters for iverilog: package first, then modules, then testbench
RTL_SRCS := \
    $(RTL_DIR)/axi4_pkg.sv          \
    $(RTL_DIR)/axi4_if.sv           \
    $(RTL_DIR)/sync_sram.sv         \
    $(RTL_DIR)/axi4_slave.sv        \
    $(RTL_DIR)/axi4_master.sv       \
    $(RTL_DIR)/axi4_crossbar_2x2.sv \
    $(RTL_DIR)/axi4_top.sv

TB_SRCS := \
    $(TB_DIR)/axi4_tb.sv

ALL_SRCS := $(RTL_SRCS) $(TB_SRCS)

# ── Output ────────────────────────────────────────────────────────────────────
SIM_OUT  := sim_out
VCD_FILE := axi4_tb.vcd
LOG_FILE := sim.log

# =============================================================================
# Icarus Verilog
# =============================================================================
ifeq ($(SIM), iverilog)

IVFLAGS := -g2012 -Wall -Wno-timescale -o $(SIM_OUT) $(ALL_SRCS)

.PHONY: all compile run clean wave help

all: run

compile:
	iverilog $(IVFLAGS)

run: compile
	vvp $(SIM_OUT) | tee $(LOG_FILE)

wave: run
	gtkwave $(VCD_FILE) &

endif

# =============================================================================
# ModelSim / Questa
# =============================================================================
ifeq ($(SIM), modelsim)

VLIB := vlib work
VMAP := vmap work work
VLOG := vlog -sv -work work +acc

.PHONY: all compile run clean wave help

all: run

compile:
	$(VLIB)
	$(VMAP)
	$(VLOG) $(ALL_SRCS)

run: compile
	vsim -c work.axi4_tb -do "run -all; quit" | tee $(LOG_FILE)

wave: compile
	vsim work.axi4_tb -do "add wave -r /*; run -all"

endif

# =============================================================================
# Cadence Xcelium
# =============================================================================
ifeq ($(SIM), xrun)

XRUN_FLAGS := -sv -access +rwc -timescale 1ns/1ps \
              -top axi4_tb -l $(LOG_FILE)

.PHONY: all compile run clean wave help

all: run

compile run:
	xrun $(XRUN_FLAGS) $(ALL_SRCS)

wave: run
	simvision -waves xrun.shm &

endif

# =============================================================================
# Xilinx Vivado (batch simulation)
# =============================================================================
ifeq ($(SIM), vivado)

XVLOG_FLAGS := --sv -i $(RTL_DIR)
XELAB_FLAGS := -top axi4_tb -snapshot axi4_snap
XSIM_FLAGS  := axi4_snap --runall

.PHONY: all compile run clean wave help

all: run

compile:
	xvlog $(XVLOG_FLAGS) $(ALL_SRCS)
	xelab $(XELAB_FLAGS)

run: compile
	xsim $(XSIM_FLAGS) | tee $(LOG_FILE)

wave: compile
	xsim axi4_snap --gui &

endif

# =============================================================================
# Common targets
# =============================================================================
clean:
	rm -rf $(SIM_OUT) $(VCD_FILE) $(LOG_FILE) \
	    work/ *.wlf *.vstf xrun.log xrun.shm \
	    xsim.dir *.pb *.jou *.str

help:
	@echo "Usage: make [SIM=iverilog|modelsim|xrun|vivado] [TARGET]"
	@echo ""
	@echo "Targets:"
	@echo "  all      — compile and run (default)"
	@echo "  compile  — compile only"
	@echo "  run      — compile and simulate"
	@echo "  wave     — run then open waveform viewer"
	@echo "  clean    — remove all generated files"
	@echo ""
	@echo "Examples:"
	@echo "  make                        # Icarus Verilog"
	@echo "  make SIM=modelsim wave      # ModelSim with waveform"
	@echo "  make SIM=xrun               # Cadence Xcelium"
