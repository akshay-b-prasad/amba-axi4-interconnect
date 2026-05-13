// =============================================================================
// Synchronous True Dual-Port SRAM
// =============================================================================
// Provides independent read and write ports, both clocked on the same edge.
// Byte-granular write strobes on the write port.
//
// Read-first semantics: when both ports access the same address simultaneously,
// the read port returns the OLD value (before the write takes effect).
//
// Synthesis notes:
//   - Xilinx Vivado: infers Simple Dual-Port BRAM (WRITE_FIRST mode disabled)
//   - For larger depths, add (* ram_style = "block" *) attribute if needed
// =============================================================================

module sync_sram #(
  parameter int DATA_WIDTH = 32,
  parameter int DEPTH      = 16384,              // Number of words
  parameter int ADDR_WIDTH = $clog2(DEPTH)
) (
  input  logic                    clk_i,

  // Write port (synchronous, byte-enable granularity)
  input  logic                    wr_en_i,
  input  logic [DATA_WIDTH/8-1:0] wr_strb_i,
  input  logic [ADDR_WIDTH-1:0]   wr_addr_i,
  input  logic [DATA_WIDTH-1:0]   wr_data_i,

  // Read port (synchronous, 1-cycle latency)
  input  logic                    rd_en_i,
  input  logic [ADDR_WIDTH-1:0]   rd_addr_i,
  output logic [DATA_WIDTH-1:0]   rd_data_o
);

  localparam int STRB_WIDTH = DATA_WIDTH / 8;

  // Memory array — synthesizes to BRAM on FPGA, SRAM cells in ASIC flow
  logic [DATA_WIDTH-1:0] mem [0:DEPTH-1];

  // ---------------------------------------------------------------------------
  // Write port — byte-granular write enable
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i) begin
    if (wr_en_i) begin
      for (int b = 0; b < STRB_WIDTH; b++) begin
        if (wr_strb_i[b]) begin
          mem[wr_addr_i][b*8 +: 8] <= wr_data_i[b*8 +: 8];
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Read port — 1-cycle registered output
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i) begin
    if (rd_en_i) begin
      rd_data_o <= mem[rd_addr_i];
    end
  end

endmodule : sync_sram
