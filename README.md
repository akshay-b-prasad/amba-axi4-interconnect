# AMBA AXI4 Interconnect

A fully synthesizable, parameterized AXI4 interconnect written in SystemVerilog,
targeting ASIC and FPGA implementation.  Designed to demonstrate senior-level RTL
engineering: protocol correctness, burst handling, multiple outstanding transactions,
and system-level arbitration.

## Architecture

```
┌──────────────┐   AXI4   ┌──────────────────────┐   AXI4   ┌──────────────────┐
│  Master 0    │ ◄──────► │                      │ ◄──────► │ Slave 0  (64 KB) │
│ (axi4_master)│          │  2×2 Non-Blocking    │          │  0x0000_0000     │
├──────────────┤          │     Crossbar         │          ├──────────────────┤
│  Master 1    │ ◄──────► │ (axi4_crossbar_2x2)  │ ◄──────► │ Slave 1  (64 KB) │
│ (axi4_master)│          │                      │          │  0x0001_0000     │
└──────────────┘          └──────────────────────┘          └──────────────────┘
                                                                  (axi4_slave +
                                                                   sync_sram)
```

## Memory Map

| Slave | Base Address | Size | Description |
|-------|-------------|------|-------------|
| 0     | `0x0000_0000` | 64 KB | Synchronous SRAM |
| 1     | `0x0001_0000` | 64 KB | Synchronous SRAM |

## Features

### AXI4 Protocol
- **Full AXI4** (not AXI4-Lite): burst lengths up to 256 beats
- **All burst types**: `FIXED`, `INCR`, `WRAP`
- **Byte strobes** on all write paths (byte-granular writes)
- **Multiple outstanding transactions**: 4 in-flight writes + 4 in-flight reads per slave
- Correct VALID/READY handshake on all 5 channels (AW, W, B, AR, R)

### Crossbar
- **Non-blocking**: Master 0 and Master 1 can transact with different slaves simultaneously
- **Round-robin arbitration** per slave (write address and read address channels)
- **ID extension**: prepends 1-bit master index to AXI ID; slaves see extended IDs; responses
  are de-multiplexed back to the originating master using the MSB of the returned ID
- **Write-data routing**: per-master W-route FIFOs ensure write data follows the accepted AW

### RTL Quality
- All sequential logic uses `always_ff`; all combinational logic uses `always_comb` or `assign`
- `logic` type throughout (no `reg` / `wire` except at module boundaries)
- Parameterized data width, address width, ID width, SRAM depth, and outstanding depth
- `$clog2`-based address width calculation — no hard-coded magic numbers
- Synthesizable on Xilinx Vivado, Cadence Genus, Synopsys DC
- SRAM synthesizes to Block RAM on FPGA via standard inference patterns

## File Structure

```
amba-axi4-interconnect/
├── rtl/
│   ├── axi4_pkg.sv          Protocol types, burst enums, next-address function
│   ├── axi4_if.sv           SystemVerilog interface (master/slave/monitor modports)
│   ├── sync_sram.sv         True dual-port synchronous SRAM (1-cycle read latency)
│   ├── axi4_slave.sv        AXI4 slave FSM + SRAM controller
│   ├── axi4_master.sv       AXI4 master transaction generator
│   ├── axi4_crossbar_2x2.sv 2-master × 2-slave non-blocking crossbar
│   └── axi4_top.sv          Top-level integration (memory map wiring)
├── tb/
│   └── axi4_tb.sv           Self-checking testbench (8 test scenarios)
├── sim/
│   └── Makefile             Multi-simulator build system
├── constraints/
│   └── timing.xdc           Xilinx timing constraints (250 MHz target)
└── README.md
```

## Running Simulation

### Icarus Verilog (free, open source)

```bash
cd sim
make              # compile + run
make wave         # run then open GTKWave
```

### ModelSim / Questa

```bash
cd sim
make SIM=modelsim
make SIM=modelsim wave
```

### Cadence Xcelium

```bash
cd sim
make SIM=xrun
```

### Xilinx Vivado (batch)

```bash
cd sim
make SIM=vivado
```

## Test Scenarios

| # | Test | Master | Slave | Notes |
|---|------|--------|-------|-------|
| 1 | Single write + readback | M0 | S0 | 1-beat INCR, scoreboard check |
| 2 | 8-beat INCR burst | M0 | S0 | Full burst write then read |
| 3 | WRAP burst (4 beats) | M1 | S1 | Address wraps at 16-byte boundary |
| 4 | Byte write strobes | M0 | S0 | Partial word write (lower 2 bytes) |
| 5 | RREADY back-pressure | M0 | S0 | Consumer holds RREADY low for 5 cycles |
| 6 | Cross-slave concurrency | M0+M1 | S0+S1 | Both masters active simultaneously |
| 7 | Arbiter contention | M0+M1 | S0 | Round-robin arbiter under load |
| 8 | 16-beat burst | M0 | S0 | Larger burst, all beats verified |

## Key Design Decisions

### Why a W-route FIFO in the crossbar?
AXI4 decouples the write address (AW) and write data (W) channels — W beats carry no ID.
The crossbar must remember which slave each master's accepted AW went to, so it can route
the subsequent W beats to the correct slave.  A per-master FIFO stores the slave index;
it is pushed on AW-accept and popped on WLAST.

### Why serialise outstanding reads in the slave?
The current slave processes one read burst at a time for clarity.  A pipelined version
would issue the next SRAM read while outputting the current beat, achieving 1-cycle
throughput.  This is noted in the source and is a straightforward optimisation.

### ID Extension
The crossbar prepends a 1-bit master index to every AXI ID forwarded to slaves.  Slave-side
ID width = `MSTR_ID_W + 1`.  When responses return (`BID`, `RID`), the crossbar strips the
MSB to recover the original ID and routes the response to the correct master port.  This is
the standard technique used in ARM CoreLink and Synopsys DesignWare AXI crossbars.

## FPGA Target

Constraints target Xilinx UltraScale+ at **250 MHz**.  The SRAM instances will be inferred
as Block RAM.  Estimated resource utilisation at default parameters (32-bit, 2×64 KB):

| Resource | Estimate |
|----------|---------|
| LUTs     | ~800    |
| FFs      | ~600    |
| BRAM 18K | 4       |

## Protocol Reference

- AMBA AXI and ACE Protocol Specification — ARM IHI0022H
- [ARM Developer: AXI Protocol](https://developer.arm.com/documentation/ihi0022/latest/)
