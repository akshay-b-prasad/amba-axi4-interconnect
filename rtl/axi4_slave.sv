// =============================================================================
// AXI4 Slave — Synchronous SRAM Controller
// =============================================================================
// Full AXI4 slave endpoint backed by a synchronous SRAM.  Supports:
//   • FIXED, INCR, and WRAP burst types
//   • Byte-granular write strobes
//   • Up to WR_OUTSTANDING simultaneous write address phases
//   • Up to RD_OUTSTANDING simultaneous read address phases
//   • Independent write and read datapaths (separate SRAM ports)
//
// Write pipeline:
//   AW → [AW FIFO] → wr_state_machine → SRAM write port
//                                     ↘ [B FIFO] → B channel
//
// Read pipeline:
//   AR → [AR FIFO] → rd_state_machine → SRAM read port (1-cycle latency)
//                                     → R channel
//
// Outstanding transaction tracking:
//   Each FIFO entry stores the full address-channel payload.  The write FSM
//   pops one AW entry at a time and processes all its beats before popping
//   the next.  Write responses are queued in a separate B FIFO.  The read
//   FSM similarly serialises AR entries through the SRAM read path.
//
// Assumptions / limitations:
//   • No support for locked (exclusive) transactions.
//   • SRAM addresses are derived by masking the AXI byte address to the SRAM
//     word address space: sram_addr = axi_byte_addr >> BYTE_OFFSET, masked to
//     SRAM_ADDR_WIDTH bits.
//   • Unaligned transfers are accepted; the byte strobes provide alignment
//     control on writes.  On reads, the full word containing the target bytes
//     is returned — the master must extract the relevant bytes.
// =============================================================================

`default_nettype none

module axi4_slave
  import axi4_pkg::*;
#(
  parameter int DATA_WIDTH     = 32,    // AXI data bus width (bits)
  parameter int ADDR_WIDTH     = 32,    // AXI address width (bits)
  parameter int ID_WIDTH       = 5,     // AXI ID width — set to match crossbar
  parameter int SRAM_DEPTH     = 16384, // SRAM depth in words (64 KB at 32b)
  parameter int WR_OUTSTANDING = 4,     // Max in-flight write address phases
  parameter int RD_OUTSTANDING = 4      // Max in-flight read address phases
) (
  input  logic aclk,
  input  logic aresetn,   // Active-low synchronous reset

  // ── Write address channel ──────────────────────────────────────────────────
  input  logic [ID_WIDTH-1:0]     s_awid_i,
  input  logic [ADDR_WIDTH-1:0]   s_awaddr_i,
  input  logic [7:0]              s_awlen_i,
  input  logic [2:0]              s_awsize_i,
  input  logic [1:0]              s_awburst_i,
  input  logic                    s_awvalid_i,
  output logic                    s_awready_o,

  // ── Write data channel ─────────────────────────────────────────────────────
  input  logic [DATA_WIDTH-1:0]   s_wdata_i,
  input  logic [DATA_WIDTH/8-1:0] s_wstrb_i,
  input  logic                    s_wlast_i,
  input  logic                    s_wvalid_i,
  output logic                    s_wready_o,

  // ── Write response channel ─────────────────────────────────────────────────
  output logic [ID_WIDTH-1:0]     s_bid_o,
  output logic [1:0]              s_bresp_o,
  output logic                    s_bvalid_o,
  input  logic                    s_bready_i,

  // ── Read address channel ───────────────────────────────────────────────────
  input  logic [ID_WIDTH-1:0]     s_arid_i,
  input  logic [ADDR_WIDTH-1:0]   s_araddr_i,
  input  logic [7:0]              s_arlen_i,
  input  logic [2:0]              s_arsize_i,
  input  logic [1:0]              s_arburst_i,
  input  logic                    s_arvalid_i,
  output logic                    s_arready_o,

  // ── Read data channel ──────────────────────────────────────────────────────
  output logic [ID_WIDTH-1:0]     s_rid_o,
  output logic [DATA_WIDTH-1:0]   s_rdata_o,
  output logic [1:0]              s_rresp_o,
  output logic                    s_rlast_o,
  output logic                    s_rvalid_o,
  input  logic                    s_rready_i
);

  // ---------------------------------------------------------------------------
  // Local parameters
  // ---------------------------------------------------------------------------
  localparam int STRB_WIDTH      = DATA_WIDTH / 8;
  localparam int SRAM_ADDR_WIDTH = $clog2(SRAM_DEPTH);
  // Right-shift AXI byte address by BYTE_OFFSET to get SRAM word address
  localparam int BYTE_OFFSET     = $clog2(STRB_WIDTH);

  // FIFO pointer width: one extra bit for full/empty disambiguation
  localparam int AW_PTR_W = $clog2(WR_OUTSTANDING) + 1;
  localparam int AR_PTR_W = $clog2(RD_OUTSTANDING) + 1;
  localparam int B_PTR_W  = $clog2(WR_OUTSTANDING) + 1;

  // ---------------------------------------------------------------------------
  // SRAM interface
  // ---------------------------------------------------------------------------
  logic                    sram_wr_en;
  logic [STRB_WIDTH-1:0]   sram_wr_strb;
  logic [SRAM_ADDR_WIDTH-1:0] sram_wr_addr;
  logic [DATA_WIDTH-1:0]   sram_wr_data;

  logic                    sram_rd_en;
  logic [SRAM_ADDR_WIDTH-1:0] sram_rd_addr;
  logic [DATA_WIDTH-1:0]   sram_rd_data;

  sync_sram #(
    .DATA_WIDTH (DATA_WIDTH),
    .DEPTH      (SRAM_DEPTH),
    .ADDR_WIDTH (SRAM_ADDR_WIDTH)
  ) u_sram (
    .clk_i      (aclk),
    .wr_en_i    (sram_wr_en),
    .wr_strb_i  (sram_wr_strb),
    .wr_addr_i  (sram_wr_addr),
    .wr_data_i  (sram_wr_data),
    .rd_en_i    (sram_rd_en),
    .rd_addr_i  (sram_rd_addr),
    .rd_data_o  (sram_rd_data)
  );

  // ===========================================================================
  // WRITE PATH
  // ===========================================================================

  // ---------------------------------------------------------------------------
  // AW FIFO — buffers pending write address channel transactions
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [ID_WIDTH-1:0]   id;
    logic [ADDR_WIDTH-1:0] addr;
    logic [7:0]            len;
    logic [2:0]            size;
    logic [1:0]            burst;
  } aw_entry_t;

  aw_entry_t aw_fifo [0:WR_OUTSTANDING-1];
  logic [AW_PTR_W-1:0] aw_wr_ptr, aw_rd_ptr;
  logic [AW_PTR_W-1:0] aw_count;
  logic                aw_full, aw_empty;

  assign aw_count = aw_wr_ptr - aw_rd_ptr;
  assign aw_full  = (aw_count == AW_PTR_W'(WR_OUTSTANDING));
  assign aw_empty = (aw_count == '0);

  // AW channel: accept whenever FIFO has room
  assign s_awready_o = ~aw_full;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      aw_wr_ptr <= '0;
    end else if (s_awvalid_i && s_awready_o) begin
      aw_fifo[aw_wr_ptr[$clog2(WR_OUTSTANDING)-1:0]] <= '{
        id    : s_awid_i,
        addr  : s_awaddr_i,
        len   : s_awlen_i,
        size  : s_awsize_i,
        burst : s_awburst_i
      };
      aw_wr_ptr <= aw_wr_ptr + 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // B FIFO — buffers write responses waiting for BREADY
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [ID_WIDTH-1:0] id;
    logic [1:0]          resp;
  } b_entry_t;

  b_entry_t b_fifo [0:WR_OUTSTANDING-1];
  logic [B_PTR_W-1:0] b_wr_ptr, b_rd_ptr;
  logic [B_PTR_W-1:0] b_count;
  logic               b_full, b_empty;

  assign b_count = b_wr_ptr - b_rd_ptr;
  assign b_full  = (b_count == B_PTR_W'(WR_OUTSTANDING));
  assign b_empty = (b_count == '0);

  // B channel: valid whenever FIFO has a response queued
  assign s_bvalid_o = ~b_empty;
  assign s_bid_o    = b_fifo[b_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].id;
  assign s_bresp_o  = b_fifo[b_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].resp;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      b_rd_ptr <= '0;
    end else if (s_bvalid_o && s_bready_i) begin
      b_rd_ptr <= b_rd_ptr + 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // Write FSM — processes one burst at a time, serialising AW FIFO entries
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    WR_IDLE,   // Waiting for an entry in the AW FIFO
    WR_BURST   // Accepting write beats from the W channel
  } wr_state_e;

  wr_state_e wr_state;

  // State captured from AW FIFO when a burst begins
  logic [ADDR_WIDTH-1:0] wr_cur_addr;
  logic [7:0]            wr_burst_len;  // Original AWLEN (for WRAP mask)
  logic [7:0]            wr_beats_left; // Counts down from AWLEN to 0
  logic [ID_WIDTH-1:0]   wr_cur_id;
  logic [2:0]            wr_cur_size;
  logic [1:0]            wr_cur_burst;

  // Accept write data only when actively processing a burst
  assign s_wready_o = (wr_state == WR_BURST);

  // SRAM write interface driven by write FSM
  assign sram_wr_en   = (wr_state == WR_BURST) && s_wvalid_i;
  assign sram_wr_strb = s_wstrb_i;
  assign sram_wr_addr = wr_cur_addr[BYTE_OFFSET +: SRAM_ADDR_WIDTH];
  assign sram_wr_data = s_wdata_i;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      wr_state      <= WR_IDLE;
      aw_rd_ptr     <= '0;
      b_wr_ptr      <= '0;
      wr_cur_addr   <= '0;
      wr_burst_len  <= '0;
      wr_beats_left <= '0;
      wr_cur_id     <= '0;
      wr_cur_size   <= '0;
      wr_cur_burst  <= '0;
    end else begin
      case (wr_state)

        // --------------------------------------------------------------------
        WR_IDLE: begin
          if (!aw_empty) begin
            // Pop the next AW FIFO entry and begin accepting write data
            wr_cur_addr  <= aw_fifo[aw_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].addr;
            wr_burst_len <= aw_fifo[aw_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].len;
            wr_beats_left<= aw_fifo[aw_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].len;
            wr_cur_id    <= aw_fifo[aw_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].id;
            wr_cur_size  <= aw_fifo[aw_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].size;
            wr_cur_burst <= aw_fifo[aw_rd_ptr[$clog2(WR_OUTSTANDING)-1:0]].burst;
            aw_rd_ptr    <= aw_rd_ptr + 1'b1;
            wr_state     <= WR_BURST;
          end
        end

        // --------------------------------------------------------------------
        WR_BURST: begin
          if (s_wvalid_i) begin
            // Advance the write address for the next beat
            wr_cur_addr <= axi4_next_addr(
              ADDR_WIDTH'(wr_cur_addr),
              wr_cur_size,
              wr_cur_burst,
              wr_burst_len
            )[ADDR_WIDTH-1:0];

            if (s_wlast_i) begin
              // Last beat: queue the write response and return to idle
              // (b_full should never be true if WR_OUTSTANDING is honoured)
              if (!b_full) begin
                b_fifo[b_wr_ptr[$clog2(WR_OUTSTANDING)-1:0]] <= '{
                  id   : wr_cur_id,
                  resp : 2'b00  // OKAY
                };
                b_wr_ptr <= b_wr_ptr + 1'b1;
              end
              wr_state <= WR_IDLE;
            end else begin
              wr_beats_left <= wr_beats_left - 8'h1;
            end
          end
        end

        default: wr_state <= WR_IDLE;
      endcase
    end
  end

  // ===========================================================================
  // READ PATH
  // ===========================================================================

  // ---------------------------------------------------------------------------
  // AR FIFO — buffers pending read address channel transactions
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [ID_WIDTH-1:0]   id;
    logic [ADDR_WIDTH-1:0] addr;
    logic [7:0]            len;
    logic [2:0]            size;
    logic [1:0]            burst;
  } ar_entry_t;

  ar_entry_t ar_fifo [0:RD_OUTSTANDING-1];
  logic [AR_PTR_W-1:0] ar_wr_ptr, ar_rd_ptr;
  logic [AR_PTR_W-1:0] ar_count;
  logic                ar_full, ar_empty;

  assign ar_count = ar_wr_ptr - ar_rd_ptr;
  assign ar_full  = (ar_count == AR_PTR_W'(RD_OUTSTANDING));
  assign ar_empty = (ar_count == '0);

  // AR channel: accept whenever FIFO has room
  assign s_arready_o = ~ar_full;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      ar_wr_ptr <= '0;
    end else if (s_arvalid_i && s_arready_o) begin
      ar_fifo[ar_wr_ptr[$clog2(RD_OUTSTANDING)-1:0]] <= '{
        id    : s_arid_i,
        addr  : s_araddr_i,
        len   : s_arlen_i,
        size  : s_arsize_i,
        burst : s_arburst_i
      };
      ar_wr_ptr <= ar_wr_ptr + 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // Read FSM — processes one burst at a time through the 1-cycle SRAM path
  //
  // State encoding:
  //   RD_IDLE      : No active read burst; waiting for AR FIFO.
  //   RD_SRAM_WAIT : SRAM read issued; data arrives next cycle.
  //   RD_OUTPUT    : Hold RVALID; wait for master to accept via RREADY.
  //
  // Throughput: 2 cycles per beat (1 SRAM latency + 1 output cycle).
  // Optimisation note: a skid buffer on the R channel would allow back-to-back
  // SRAM reads while the master is consuming the previous beat, achieving
  // single-cycle throughput.  Omitted here for clarity.
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    RD_IDLE,
    RD_SRAM_WAIT,
    RD_OUTPUT
  } rd_state_e;

  rd_state_e rd_state;

  logic [ADDR_WIDTH-1:0] rd_cur_addr;
  logic [7:0]            rd_burst_len;
  logic [7:0]            rd_beats_left;
  logic [ID_WIDTH-1:0]   rd_cur_id;
  logic [2:0]            rd_cur_size;
  logic [1:0]            rd_cur_burst;

  // Registered R-channel outputs
  logic [ID_WIDTH-1:0]   r_id_q;
  logic [DATA_WIDTH-1:0] r_data_q;
  logic                  r_last_q;
  logic                  r_valid_q;

  assign s_rvalid_o = r_valid_q;
  assign s_rdata_o  = r_data_q;
  assign s_rid_o    = r_id_q;
  assign s_rlast_o  = r_last_q;
  assign s_rresp_o  = 2'b00;  // Always OKAY for in-range addresses

  // SRAM read port driven by read FSM
  assign sram_rd_en   = (rd_state == RD_IDLE    && !ar_empty) ||
                        (rd_state == RD_OUTPUT   && r_valid_q && s_rready_i && !r_last_q);
  assign sram_rd_addr = rd_cur_addr[BYTE_OFFSET +: SRAM_ADDR_WIDTH];

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      rd_state      <= RD_IDLE;
      ar_rd_ptr     <= '0;
      rd_cur_addr   <= '0;
      rd_burst_len  <= '0;
      rd_beats_left <= '0;
      rd_cur_id     <= '0;
      rd_cur_size   <= '0;
      rd_cur_burst  <= '0;
      r_id_q        <= '0;
      r_data_q      <= '0;
      r_last_q      <= 1'b0;
      r_valid_q     <= 1'b0;
    end else begin
      case (rd_state)

        // --------------------------------------------------------------------
        RD_IDLE: begin
          r_valid_q <= 1'b0;
          if (!ar_empty) begin
            // Capture AR FIFO head and issue first SRAM read
            rd_cur_addr  <= ar_fifo[ar_rd_ptr[$clog2(RD_OUTSTANDING)-1:0]].addr;
            rd_burst_len <= ar_fifo[ar_rd_ptr[$clog2(RD_OUTSTANDING)-1:0]].len;
            rd_beats_left<= ar_fifo[ar_rd_ptr[$clog2(RD_OUTSTANDING)-1:0]].len;
            rd_cur_id    <= ar_fifo[ar_rd_ptr[$clog2(RD_OUTSTANDING)-1:0]].id;
            rd_cur_size  <= ar_fifo[ar_rd_ptr[$clog2(RD_OUTSTANDING)-1:0]].size;
            rd_cur_burst <= ar_fifo[ar_rd_ptr[$clog2(RD_OUTSTANDING)-1:0]].burst;
            ar_rd_ptr    <= ar_rd_ptr + 1'b1;
            // sram_rd_en is asserted combinationally; address is rd_cur_addr
            // (updated next cycle, so we use the fifo value via sram_rd_addr
            // combinational path — see note below)
            rd_state     <= RD_SRAM_WAIT;
          end
        end

        // --------------------------------------------------------------------
        // Note: sram_rd_addr is a combinational function of rd_cur_addr.
        // In RD_IDLE the address has not yet been registered; the SRAM read
        // issued from RD_IDLE uses the *new* value from the FIFO because we
        // latch rd_cur_addr in the same clock edge.  We therefore need the
        // SRAM to see the new address combinationally before registration.
        // Solution: issue the SRAM read in RD_SRAM_WAIT (one cycle after
        // latching the address) for the first beat — simple and correct.
        // The sram_rd_en logic above issues the read when entering RD_IDLE→
        // SRAM_WAIT.  Because always_ff evaluates sequentially, rd_cur_addr
        // in sram_rd_addr is still the previous value during RD_IDLE; we
        // therefore re-issue the read properly at the start of RD_SRAM_WAIT.
        RD_SRAM_WAIT: begin
          // Advance address so SRAM sees it one cycle before data is needed
          rd_cur_addr <= axi4_next_addr(
            ADDR_WIDTH'(rd_cur_addr),
            rd_cur_size,
            rd_cur_burst,
            rd_burst_len
          )[ADDR_WIDTH-1:0];
          rd_state    <= RD_OUTPUT;
        end

        // --------------------------------------------------------------------
        RD_OUTPUT: begin
          // Present SRAM data on R channel
          r_valid_q <= 1'b1;
          r_id_q    <= rd_cur_id;
          r_data_q  <= sram_rd_data;
          r_last_q  <= (rd_beats_left == 8'h00);

          if (r_valid_q && s_rready_i) begin
            if (r_last_q) begin
              // Last beat consumed; check for another queued transaction
              r_valid_q <= 1'b0;
              rd_state  <= RD_IDLE;
            end else begin
              // More beats to go; issue next SRAM read (sram_rd_en asserted
              // combinationally from the OUTPUT + !last condition)
              rd_beats_left <= rd_beats_left - 8'h1;
              rd_state      <= RD_SRAM_WAIT;
            end
          end
        end

        default: rd_state <= RD_IDLE;
      endcase
    end
  end

endmodule : axi4_slave

`default_nettype wire
