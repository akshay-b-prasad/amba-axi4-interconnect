// =============================================================================
// AXI4 Master — Parameterized Transaction Generator
// =============================================================================
// Generates AXI4 write and read transactions under software-like control.
// A simple register-mapped command interface (no AXI on the control side —
// just direct RTL ports) drives the master to issue individual transactions
// or bursts.  This is the component that drives the slave in the top-level
// integration.
//
// Supported burst types: FIXED, INCR, WRAP
// Max burst length: 256 beats (AXI4 maximum)
// Outstanding transactions: up to MAX_OUTSTANDING writes and reads in flight
//
// Usage:
//   1. Assert wr_req_i with a valid address / length / size / burst type.
//   2. Wait for wr_grant_o — the master has accepted the request.
//   3. Drive wr_data_i for each beat; wr_data_valid_i / wr_data_ready_o
//      handshake controls the flow.
//   4. Monitor wr_done_o for write response receipt.
//
//   Similarly for rd_req_i; read data appears on rd_data_o / rd_data_valid_o.
// =============================================================================

`default_nettype none

module axi4_master
  import axi4_pkg::*;
#(
  parameter int DATA_WIDTH      = 32,
  parameter int ADDR_WIDTH      = 32,
  parameter int ID_WIDTH        = 4,
  parameter int MAX_OUTSTANDING = 4   // Max simultaneous transactions per direction
) (
  input  logic aclk,
  input  logic aresetn,

  // ── AXI4 Master port ───────────────────────────────────────────────────────
  // Write address channel
  output logic [ID_WIDTH-1:0]     m_awid_o,
  output logic [ADDR_WIDTH-1:0]   m_awaddr_o,
  output logic [7:0]              m_awlen_o,
  output logic [2:0]              m_awsize_o,
  output logic [1:0]              m_awburst_o,
  output logic                    m_awvalid_o,
  input  logic                    m_awready_i,

  // Write data channel
  output logic [DATA_WIDTH-1:0]   m_wdata_o,
  output logic [DATA_WIDTH/8-1:0] m_wstrb_o,
  output logic                    m_wlast_o,
  output logic                    m_wvalid_o,
  input  logic                    m_wready_i,

  // Write response channel
  input  logic [ID_WIDTH-1:0]     m_bid_i,
  input  logic [1:0]              m_bresp_i,
  input  logic                    m_bvalid_i,
  output logic                    m_bready_o,

  // Read address channel
  output logic [ID_WIDTH-1:0]     m_arid_o,
  output logic [ADDR_WIDTH-1:0]   m_araddr_o,
  output logic [7:0]              m_arlen_o,
  output logic [2:0]              m_arsize_o,
  output logic [1:0]              m_arburst_o,
  output logic                    m_arvalid_o,
  input  logic                    m_arready_i,

  // Read data channel
  input  logic [ID_WIDTH-1:0]     m_rid_i,
  input  logic [DATA_WIDTH-1:0]   m_rdata_i,
  input  logic [1:0]              m_rresp_i,
  input  logic                    m_rlast_i,
  input  logic                    m_rvalid_i,
  output logic                    m_rready_o,

  // ── Command interface (write) ───────────────────────────────────────────────
  input  logic                    wr_req_i,       // Pulse: start a write
  output logic                    wr_grant_o,     // Pulse: request accepted
  input  logic [ADDR_WIDTH-1:0]   wr_addr_i,      // Write start address
  input  logic [7:0]              wr_len_i,       // Burst length - 1 (AWLEN)
  input  logic [2:0]              wr_size_i,      // Transfer size (AWSIZE)
  input  logic [1:0]              wr_burst_i,     // Burst type (AWBURST)
  input  logic [ID_WIDTH-1:0]     wr_id_i,        // Transaction ID

  // Write data feed
  input  logic [DATA_WIDTH-1:0]   wr_data_i,
  input  logic [DATA_WIDTH/8-1:0] wr_strb_i,
  input  logic                    wr_data_valid_i,
  output logic                    wr_data_ready_o, // Ready to accept next data word

  // Write completion
  output logic                    wr_done_o,      // Pulse: BRESP received
  output logic [1:0]              wr_resp_o,      // BRESP value

  // ── Command interface (read) ────────────────────────────────────────────────
  input  logic                    rd_req_i,
  output logic                    rd_grant_o,
  input  logic [ADDR_WIDTH-1:0]   rd_addr_i,
  input  logic [7:0]              rd_len_i,
  input  logic [2:0]              rd_size_i,
  input  logic [1:0]              rd_burst_i,
  input  logic [ID_WIDTH-1:0]     rd_id_i,

  // Read data output
  output logic [DATA_WIDTH-1:0]   rd_data_o,
  output logic [ID_WIDTH-1:0]     rd_id_o,
  output logic                    rd_data_valid_o, // Beat valid
  output logic                    rd_data_last_o,  // Final beat of burst
  input  logic                    rd_data_ready_i  // Consumer ready
);

  // ---------------------------------------------------------------------------
  // Local parameters
  // ---------------------------------------------------------------------------
  localparam int STRB_WIDTH = DATA_WIDTH / 8;
  localparam int CNT_W      = $clog2(MAX_OUTSTANDING) + 1;

  // ===========================================================================
  // WRITE PATH
  // ===========================================================================

  // ---------------------------------------------------------------------------
  // Write address FSM
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    WAW_IDLE,    // No active AW transaction
    WAW_SEND,    // Driving AWVALID, waiting for AWREADY
    WAW_WAIT_B   // AW sent; waiting for BRESP (if max outstanding reached)
  } waw_state_e;

  waw_state_e waw_state;

  // Buffered write address parameters (latched on wr_req)
  logic [ADDR_WIDTH-1:0] aw_addr_buf;
  logic [7:0]            aw_len_buf;
  logic [2:0]            aw_size_buf;
  logic [1:0]            aw_burst_buf;
  logic [ID_WIDTH-1:0]   aw_id_buf;

  // Outstanding write transaction counter
  logic [CNT_W-1:0] wr_outstanding;
  logic             wr_can_issue;
  assign wr_can_issue = (wr_outstanding < CNT_W'(MAX_OUTSTANDING));

  assign m_awid_o    = aw_id_buf;
  assign m_awaddr_o  = aw_addr_buf;
  assign m_awlen_o   = aw_len_buf;
  assign m_awsize_o  = aw_size_buf;
  assign m_awburst_o = aw_burst_buf;
  assign m_awvalid_o = (waw_state == WAW_SEND);
  assign wr_grant_o  = wr_req_i && (waw_state == WAW_IDLE) && wr_can_issue;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      waw_state   <= WAW_IDLE;
      aw_addr_buf <= '0;
      aw_len_buf  <= '0;
      aw_size_buf <= '0;
      aw_burst_buf<= '0;
      aw_id_buf   <= '0;
    end else begin
      case (waw_state)
        WAW_IDLE: begin
          if (wr_req_i && wr_can_issue) begin
            aw_addr_buf  <= wr_addr_i;
            aw_len_buf   <= wr_len_i;
            aw_size_buf  <= wr_size_i;
            aw_burst_buf <= wr_burst_i;
            aw_id_buf    <= wr_id_i;
            waw_state    <= WAW_SEND;
          end
        end
        WAW_SEND: begin
          if (m_awready_i) begin
            waw_state <= WAW_IDLE;
          end
        end
        default: waw_state <= WAW_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Write data FSM — follows the write address burst parameters
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    WD_IDLE,
    WD_BURST
  } wd_state_e;

  wd_state_e wd_state;

  logic [7:0] wd_beats_left;

  assign m_wvalid_o      = (wd_state == WD_BURST) && wr_data_valid_i;
  assign m_wdata_o       = wr_data_i;
  assign m_wstrb_o       = wr_strb_i;
  assign m_wlast_o       = (wd_state == WD_BURST) && (wd_beats_left == 8'h00);
  assign wr_data_ready_o = (wd_state == WD_BURST) && m_wready_i;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      wd_state     <= WD_IDLE;
      wd_beats_left<= '0;
    end else begin
      case (wd_state)
        WD_IDLE: begin
          // Start data phase when AW is accepted (same cycle AW is sent/granted)
          if (wr_req_i && wr_can_issue && (waw_state == WAW_IDLE)) begin
            wd_beats_left <= wr_len_i;
            wd_state      <= WD_BURST;
          end
        end
        WD_BURST: begin
          if (m_wvalid_o && m_wready_i) begin
            if (m_wlast_o) begin
              wd_state <= WD_IDLE;
            end else begin
              wd_beats_left <= wd_beats_left - 8'h1;
            end
          end
        end
        default: wd_state <= WD_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Write response receiver
  // ---------------------------------------------------------------------------
  assign m_bready_o = 1'b1;  // Always ready to accept responses
  assign wr_done_o  = m_bvalid_i && m_bready_o;
  assign wr_resp_o  = m_bresp_i;

  // Outstanding write counter: +1 on AW accepted, -1 on B accepted
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      wr_outstanding <= '0;
    end else begin
      case ({m_awvalid_o && m_awready_i, m_bvalid_i && m_bready_o})
        2'b10:   wr_outstanding <= wr_outstanding + 1'b1;
        2'b01:   wr_outstanding <= wr_outstanding - 1'b1;
        default: ;  // 2'b11: no change; 2'b00: no change
      endcase
    end
  end

  // ===========================================================================
  // READ PATH
  // ===========================================================================

  // ---------------------------------------------------------------------------
  // Read address FSM
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    RAR_IDLE,
    RAR_SEND
  } rar_state_e;

  rar_state_e rar_state;

  logic [ADDR_WIDTH-1:0] ar_addr_buf;
  logic [7:0]            ar_len_buf;
  logic [2:0]            ar_size_buf;
  logic [1:0]            ar_burst_buf;
  logic [ID_WIDTH-1:0]   ar_id_buf;

  logic [CNT_W-1:0] rd_outstanding;
  logic             rd_can_issue;
  assign rd_can_issue = (rd_outstanding < CNT_W'(MAX_OUTSTANDING));

  assign m_arid_o    = ar_id_buf;
  assign m_araddr_o  = ar_addr_buf;
  assign m_arlen_o   = ar_len_buf;
  assign m_arsize_o  = ar_size_buf;
  assign m_arburst_o = ar_burst_buf;
  assign m_arvalid_o = (rar_state == RAR_SEND);
  assign rd_grant_o  = rd_req_i && (rar_state == RAR_IDLE) && rd_can_issue;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      rar_state    <= RAR_IDLE;
      ar_addr_buf  <= '0;
      ar_len_buf   <= '0;
      ar_size_buf  <= '0;
      ar_burst_buf <= '0;
      ar_id_buf    <= '0;
    end else begin
      case (rar_state)
        RAR_IDLE: begin
          if (rd_req_i && rd_can_issue) begin
            ar_addr_buf  <= rd_addr_i;
            ar_len_buf   <= rd_len_i;
            ar_size_buf  <= rd_size_i;
            ar_burst_buf <= rd_burst_i;
            ar_id_buf    <= rd_id_i;
            rar_state    <= RAR_SEND;
          end
        end
        RAR_SEND: begin
          if (m_arready_i) begin
            rar_state <= RAR_IDLE;
          end
        end
        default: rar_state <= RAR_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Read data receiver — passes beats directly to the command interface
  // ---------------------------------------------------------------------------
  assign m_rready_o      = rd_data_ready_i;
  assign rd_data_o       = m_rdata_i;
  assign rd_id_o         = m_rid_i;
  assign rd_data_valid_o = m_rvalid_i;
  assign rd_data_last_o  = m_rlast_i;

  // Outstanding read counter: +1 on AR accepted, -1 on RLAST accepted
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      rd_outstanding <= '0;
    end else begin
      case ({m_arvalid_o && m_arready_i, m_rvalid_i && m_rready_o && m_rlast_i})
        2'b10:   rd_outstanding <= rd_outstanding + 1'b1;
        2'b01:   rd_outstanding <= rd_outstanding - 1'b1;
        default: ;
      endcase
    end
  end

endmodule : axi4_master

`default_nettype wire
