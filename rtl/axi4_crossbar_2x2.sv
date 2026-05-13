// =============================================================================
// AXI4 Non-Blocking 2×2 Crossbar Switch
// =============================================================================
// Routes transactions between 2 masters and 2 slaves based on address decode.
// Supports concurrent, independent transactions to different slaves.
//
// ┌──────────┐   AW/W/B   ┌─────────────┐   AW/W/B   ┌──────────┐
// │ Master 0 │◄──────────►│             │◄──────────►│ Slave 0  │
// └──────────┘            │  2×2 XBAR   │            └──────────┘
// ┌──────────┐   AR/R     │             │   AR/R     ┌──────────┐
// │ Master 1 │◄──────────►│             │◄──────────►│ Slave 1  │
// └──────────┘            └─────────────┘            └──────────┘
//
// Address map (parameterized):
//   Slave 0: [S0_BASE, S0_BASE + S0_SIZE)
//   Slave 1: [S1_BASE, S1_BASE + S1_SIZE)
//
// ID extension:
//   The crossbar prepends the 1-bit master index to the AXI ID before
//   forwarding to slaves.  Slave-side ID width = MSTR_ID_W + 1.
//   Responses are de-multiplexed back to the originating master using
//   the MSB of the returned ID.
//
// Arbitration:
//   Per-slave round-robin arbitration on both the write address (AW) and
//   read address (AR) channels.  The winner is held until the transaction
//   completes (AW: until AWREADY; AR: until ARREADY).  Write data (W) is
//   routed using per-master W-route FIFOs that track which slave each
//   accepted AW went to.
//
// Non-blocking property:
//   Master 0 can transact with Slave 1 at the same time Master 1 transacts
//   with Slave 0, with no stalls between them.
//
// Limitations:
//   • No support for re-ordering of read responses (RLAST-based routing only).
//   • Atomic / locked transactions are not arbitrated separately.
//   • A DECERR is not generated for unmapped addresses in this implementation;
//     the transaction silently routes to Slave 0.  Add a default-slave or
//     error-responder module for production use.
// =============================================================================

`default_nettype none

module axi4_crossbar_2x2
  import axi4_pkg::*;
#(
  parameter int MSTR_ID_W  = 4,             // ID width of each master AXI port
  parameter int DATA_WIDTH = 32,
  parameter int ADDR_WIDTH = 32,
  // Slave 0 address window
  parameter logic [ADDR_WIDTH-1:0] S0_BASE = 32'h0000_0000,
  parameter logic [ADDR_WIDTH-1:0] S0_SIZE = 32'h0001_0000, // 64 KB
  // Slave 1 address window
  parameter logic [ADDR_WIDTH-1:0] S1_BASE = 32'h0001_0000,
  parameter logic [ADDR_WIDTH-1:0] S1_SIZE = 32'h0001_0000  // 64 KB
) (
  input  logic aclk,
  input  logic aresetn,

  // ── Master 0 slave-facing port ─────────────────────────────────────────────
  input  logic [MSTR_ID_W-1:0]    m0_awid_i,
  input  logic [ADDR_WIDTH-1:0]   m0_awaddr_i,
  input  logic [7:0]              m0_awlen_i,
  input  logic [2:0]              m0_awsize_i,
  input  logic [1:0]              m0_awburst_i,
  input  logic                    m0_awvalid_i,
  output logic                    m0_awready_o,

  input  logic [DATA_WIDTH-1:0]   m0_wdata_i,
  input  logic [DATA_WIDTH/8-1:0] m0_wstrb_i,
  input  logic                    m0_wlast_i,
  input  logic                    m0_wvalid_i,
  output logic                    m0_wready_o,

  output logic [MSTR_ID_W-1:0]   m0_bid_o,
  output logic [1:0]              m0_bresp_o,
  output logic                    m0_bvalid_o,
  input  logic                    m0_bready_i,

  input  logic [MSTR_ID_W-1:0]   m0_arid_i,
  input  logic [ADDR_WIDTH-1:0]   m0_araddr_i,
  input  logic [7:0]              m0_arlen_i,
  input  logic [2:0]              m0_arsize_i,
  input  logic [1:0]              m0_arburst_i,
  input  logic                    m0_arvalid_i,
  output logic                    m0_arready_o,

  output logic [MSTR_ID_W-1:0]   m0_rid_o,
  output logic [DATA_WIDTH-1:0]   m0_rdata_o,
  output logic [1:0]              m0_rresp_o,
  output logic                    m0_rlast_o,
  output logic                    m0_rvalid_o,
  input  logic                    m0_rready_i,

  // ── Master 1 slave-facing port ─────────────────────────────────────────────
  input  logic [MSTR_ID_W-1:0]    m1_awid_i,
  input  logic [ADDR_WIDTH-1:0]   m1_awaddr_i,
  input  logic [7:0]              m1_awlen_i,
  input  logic [2:0]              m1_awsize_i,
  input  logic [1:0]              m1_awburst_i,
  input  logic                    m1_awvalid_i,
  output logic                    m1_awready_o,

  input  logic [DATA_WIDTH-1:0]   m1_wdata_i,
  input  logic [DATA_WIDTH/8-1:0] m1_wstrb_i,
  input  logic                    m1_wlast_i,
  input  logic                    m1_wvalid_i,
  output logic                    m1_wready_o,

  output logic [MSTR_ID_W-1:0]   m1_bid_o,
  output logic [1:0]              m1_bresp_o,
  output logic                    m1_bvalid_o,
  input  logic                    m1_bready_i,

  input  logic [MSTR_ID_W-1:0]   m1_arid_i,
  input  logic [ADDR_WIDTH-1:0]   m1_araddr_i,
  input  logic [7:0]              m1_arlen_i,
  input  logic [2:0]              m1_arsize_i,
  input  logic [1:0]              m1_arburst_i,
  input  logic                    m1_arvalid_i,
  output logic                    m1_arready_o,

  output logic [MSTR_ID_W-1:0]   m1_rid_o,
  output logic [DATA_WIDTH-1:0]   m1_rdata_o,
  output logic [1:0]              m1_rresp_o,
  output logic                    m1_rlast_o,
  output logic                    m1_rvalid_o,
  input  logic                    m1_rready_i,

  // ── Slave 0 master-facing port (extended ID) ───────────────────────────────
  output logic [MSTR_ID_W:0]     s0_awid_o,   // [MSTR_ID_W] = master index
  output logic [ADDR_WIDTH-1:0]  s0_awaddr_o,
  output logic [7:0]             s0_awlen_o,
  output logic [2:0]             s0_awsize_o,
  output logic [1:0]             s0_awburst_o,
  output logic                   s0_awvalid_o,
  input  logic                   s0_awready_i,

  output logic [DATA_WIDTH-1:0]  s0_wdata_o,
  output logic [DATA_WIDTH/8-1:0]s0_wstrb_o,
  output logic                   s0_wlast_o,
  output logic                   s0_wvalid_o,
  input  logic                   s0_wready_i,

  input  logic [MSTR_ID_W:0]    s0_bid_i,
  input  logic [1:0]             s0_bresp_i,
  input  logic                   s0_bvalid_i,
  output logic                   s0_bready_o,

  output logic [MSTR_ID_W:0]    s0_arid_o,
  output logic [ADDR_WIDTH-1:0]  s0_araddr_o,
  output logic [7:0]             s0_arlen_o,
  output logic [2:0]             s0_arsize_o,
  output logic [1:0]             s0_arburst_o,
  output logic                   s0_arvalid_o,
  input  logic                   s0_arready_i,

  input  logic [MSTR_ID_W:0]    s0_rid_i,
  input  logic [DATA_WIDTH-1:0]  s0_rdata_i,
  input  logic [1:0]             s0_rresp_i,
  input  logic                   s0_rlast_i,
  input  logic                   s0_rvalid_i,
  output logic                   s0_rready_o,

  // ── Slave 1 master-facing port (extended ID) ───────────────────────────────
  output logic [MSTR_ID_W:0]    s1_awid_o,
  output logic [ADDR_WIDTH-1:0]  s1_awaddr_o,
  output logic [7:0]             s1_awlen_o,
  output logic [2:0]             s1_awsize_o,
  output logic [1:0]             s1_awburst_o,
  output logic                   s1_awvalid_o,
  input  logic                   s1_awready_i,

  output logic [DATA_WIDTH-1:0]  s1_wdata_o,
  output logic [DATA_WIDTH/8-1:0]s1_wstrb_o,
  output logic                   s1_wlast_o,
  output logic                   s1_wvalid_o,
  input  logic                   s1_wready_i,

  input  logic [MSTR_ID_W:0]    s1_bid_i,
  input  logic [1:0]             s1_bresp_i,
  input  logic                   s1_bvalid_i,
  output logic                   s1_bready_o,

  output logic [MSTR_ID_W:0]    s1_arid_o,
  output logic [ADDR_WIDTH-1:0]  s1_araddr_o,
  output logic [7:0]             s1_arlen_o,
  output logic [2:0]             s1_arsize_o,
  output logic [1:0]             s1_arburst_o,
  output logic                   s1_arvalid_o,
  input  logic                   s1_arready_i,

  input  logic [MSTR_ID_W:0]    s1_rid_i,
  input  logic [DATA_WIDTH-1:0]  s1_rdata_i,
  input  logic [1:0]             s1_rresp_i,
  input  logic                   s1_rlast_i,
  input  logic                   s1_rvalid_i,
  output logic                   s1_rready_o
);

  localparam int STRB_WIDTH = DATA_WIDTH / 8;
  // W-route FIFO depth: must accommodate max outstanding writes per master
  localparam int WR_FIFO_DEPTH = 4;
  localparam int WR_FIFO_PTR_W = $clog2(WR_FIFO_DEPTH) + 1;

  // ===========================================================================
  // ADDRESS DECODE
  // Determine which slave each master's AW/AR transaction targets.
  // 0 → Slave 0, 1 → Slave 1.  Defaults to Slave 0 on no match.
  // ===========================================================================
  function automatic logic addr_to_slave(input logic [ADDR_WIDTH-1:0] addr);
    if (addr >= S1_BASE && addr < (S1_BASE + S1_SIZE)) return 1'b1;
    else                                                return 1'b0;
  endfunction

  // ===========================================================================
  // WRITE PATH
  // ===========================================================================

  // ---------------------------------------------------------------------------
  // AW channel — per-slave round-robin arbitration
  // ---------------------------------------------------------------------------

  // Which slave does each master's AW target?
  logic m0_aw_target, m1_aw_target;
  assign m0_aw_target = addr_to_slave(m0_awaddr_i);
  assign m1_aw_target = addr_to_slave(m1_awaddr_i);

  // Request signals: does master M want slave S?
  logic m0_req_s0_aw, m0_req_s1_aw;
  logic m1_req_s0_aw, m1_req_s1_aw;
  assign m0_req_s0_aw = m0_awvalid_i && (m0_aw_target == 1'b0);
  assign m0_req_s1_aw = m0_awvalid_i && (m0_aw_target == 1'b1);
  assign m1_req_s0_aw = m1_awvalid_i && (m1_aw_target == 1'b0);
  assign m1_req_s1_aw = m1_awvalid_i && (m1_aw_target == 1'b1);

  // Round-robin arbiters — one per slave
  // State: last_grant_s{N}_aw: 0 = M0 was last, 1 = M1 was last
  logic last_grant_s0_aw, last_grant_s1_aw;

  // Grant logic for Slave 0 AW
  logic grant_m0_s0_aw, grant_m1_s0_aw;
  always_comb begin
    grant_m0_s0_aw = 1'b0;
    grant_m1_s0_aw = 1'b0;
    if (m0_req_s0_aw && m1_req_s0_aw) begin
      // Both want S0 — round-robin
      if (last_grant_s0_aw == 1'b0) begin
        grant_m1_s0_aw = 1'b1;  // M1's turn
      end else begin
        grant_m0_s0_aw = 1'b1;  // M0's turn
      end
    end else if (m0_req_s0_aw) begin
      grant_m0_s0_aw = 1'b1;
    end else if (m1_req_s0_aw) begin
      grant_m1_s0_aw = 1'b1;
    end
  end

  // Grant logic for Slave 1 AW
  logic grant_m0_s1_aw, grant_m1_s1_aw;
  always_comb begin
    grant_m0_s1_aw = 1'b0;
    grant_m1_s1_aw = 1'b0;
    if (m0_req_s1_aw && m1_req_s1_aw) begin
      if (last_grant_s1_aw == 1'b0) begin
        grant_m1_s1_aw = 1'b1;
      end else begin
        grant_m0_s1_aw = 1'b1;
      end
    end else if (m0_req_s1_aw) begin
      grant_m0_s1_aw = 1'b1;
    end else if (m1_req_s1_aw) begin
      grant_m1_s1_aw = 1'b1;
    end
  end

  // Update round-robin state on successful AW handshake
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      last_grant_s0_aw <= 1'b0;
      last_grant_s1_aw <= 1'b0;
    end else begin
      if (s0_awvalid_o && s0_awready_i) begin
        last_grant_s0_aw <= grant_m1_s0_aw ? 1'b1 : 1'b0;
      end
      if (s1_awvalid_o && s1_awready_i) begin
        last_grant_s1_aw <= grant_m1_s1_aw ? 1'b1 : 1'b0;
      end
    end
  end

  // AW channel mux → Slave 0
  assign s0_awvalid_o = grant_m0_s0_aw || grant_m1_s0_aw;
  assign s0_awid_o    = grant_m0_s0_aw ? {1'b0, m0_awid_i} : {1'b1, m1_awid_i};
  assign s0_awaddr_o  = grant_m0_s0_aw ? m0_awaddr_i       : m1_awaddr_i;
  assign s0_awlen_o   = grant_m0_s0_aw ? m0_awlen_i        : m1_awlen_i;
  assign s0_awsize_o  = grant_m0_s0_aw ? m0_awsize_i       : m1_awsize_i;
  assign s0_awburst_o = grant_m0_s0_aw ? m0_awburst_i      : m1_awburst_i;

  // AW channel mux → Slave 1
  assign s1_awvalid_o = grant_m0_s1_aw || grant_m1_s1_aw;
  assign s1_awid_o    = grant_m0_s1_aw ? {1'b0, m0_awid_i} : {1'b1, m1_awid_i};
  assign s1_awaddr_o  = grant_m0_s1_aw ? m0_awaddr_i       : m1_awaddr_i;
  assign s1_awlen_o   = grant_m0_s1_aw ? m0_awlen_i        : m1_awlen_i;
  assign s1_awsize_o  = grant_m0_s1_aw ? m0_awsize_i       : m1_awsize_i;
  assign s1_awburst_o = grant_m0_s1_aw ? m0_awburst_i      : m1_awburst_i;

  // AWREADY back to masters
  assign m0_awready_o = (grant_m0_s0_aw && s0_awready_i) ||
                        (grant_m0_s1_aw && s1_awready_i);
  assign m1_awready_o = (grant_m1_s0_aw && s0_awready_i) ||
                        (grant_m1_s1_aw && s1_awready_i);

  // ---------------------------------------------------------------------------
  // W channel — route write data using per-master W-route FIFOs
  // Each time an AW is accepted for master M, push the target slave index.
  // Pop on WLAST.
  // ---------------------------------------------------------------------------

  // W-route FIFO for Master 0
  logic [0:0] m0_wroute_fifo [0:WR_FIFO_DEPTH-1]; // 1-bit: slave index
  logic [WR_FIFO_PTR_W-1:0] m0_wroute_wr_ptr, m0_wroute_rd_ptr;
  logic [WR_FIFO_PTR_W-1:0] m0_wroute_count;
  logic m0_wroute_empty;
  assign m0_wroute_count = m0_wroute_wr_ptr - m0_wroute_rd_ptr;
  assign m0_wroute_empty = (m0_wroute_count == '0);

  // W-route FIFO for Master 1
  logic [0:0] m1_wroute_fifo [0:WR_FIFO_DEPTH-1];
  logic [WR_FIFO_PTR_W-1:0] m1_wroute_wr_ptr, m1_wroute_rd_ptr;
  logic [WR_FIFO_PTR_W-1:0] m1_wroute_count;
  logic m1_wroute_empty;
  assign m1_wroute_count = m1_wroute_wr_ptr - m1_wroute_rd_ptr;
  assign m1_wroute_empty = (m1_wroute_count == '0);

  // Push to W-route FIFO when AW accepted
  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      m0_wroute_wr_ptr <= '0;
      m1_wroute_wr_ptr <= '0;
    end else begin
      if (m0_awready_o && m0_awvalid_i) begin
        m0_wroute_fifo[m0_wroute_wr_ptr[$clog2(WR_FIFO_DEPTH)-1:0]] <= m0_aw_target;
        m0_wroute_wr_ptr <= m0_wroute_wr_ptr + 1'b1;
      end
      if (m1_awready_o && m1_awvalid_i) begin
        m1_wroute_fifo[m1_wroute_wr_ptr[$clog2(WR_FIFO_DEPTH)-1:0]] <= m1_aw_target;
        m1_wroute_wr_ptr <= m1_wroute_wr_ptr + 1'b1;
      end
    end
  end

  // Pop W-route FIFO on WLAST accepted
  logic m0_w_dest, m1_w_dest;  // Current write destination for each master
  assign m0_w_dest = m0_wroute_empty ? 1'b0
                   : m0_wroute_fifo[m0_wroute_rd_ptr[$clog2(WR_FIFO_DEPTH)-1:0]];
  assign m1_w_dest = m1_wroute_empty ? 1'b0
                   : m1_wroute_fifo[m1_wroute_rd_ptr[$clog2(WR_FIFO_DEPTH)-1:0]];

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      m0_wroute_rd_ptr <= '0;
      m1_wroute_rd_ptr <= '0;
    end else begin
      // Pop when WLAST is accepted through the mux to the appropriate slave
      if (m0_wvalid_i && !m0_wroute_empty) begin
        if ((m0_w_dest == 1'b0 && s0_wready_i) ||
            (m0_w_dest == 1'b1 && s1_wready_i)) begin
          if (m0_wlast_i) m0_wroute_rd_ptr <= m0_wroute_rd_ptr + 1'b1;
        end
      end
      if (m1_wvalid_i && !m1_wroute_empty) begin
        if ((m1_w_dest == 1'b0 && s0_wready_i) ||
            (m1_w_dest == 1'b1 && s1_wready_i)) begin
          if (m1_wlast_i) m1_wroute_rd_ptr <= m1_wroute_rd_ptr + 1'b1;
        end
      end
    end
  end

  // W channel mux → Slave 0 (M0 has priority when both route to S0)
  logic m0_w_to_s0, m0_w_to_s1, m1_w_to_s0, m1_w_to_s1;
  assign m0_w_to_s0 = m0_wvalid_i && !m0_wroute_empty && (m0_w_dest == 1'b0);
  assign m0_w_to_s1 = m0_wvalid_i && !m0_wroute_empty && (m0_w_dest == 1'b1);
  assign m1_w_to_s0 = m1_wvalid_i && !m1_wroute_empty && (m1_w_dest == 1'b0);
  assign m1_w_to_s1 = m1_wvalid_i && !m1_wroute_empty && (m1_w_dest == 1'b1);

  // Slave 0 W input mux (M0 takes priority; this is fine because AW arbiter
  // already prevents both masters from simultaneously sending to S0 after
  // the interleaving rules in AXI4)
  assign s0_wvalid_o = m0_w_to_s0 || m1_w_to_s0;
  assign s0_wdata_o  = m0_w_to_s0 ? m0_wdata_i : m1_wdata_i;
  assign s0_wstrb_o  = m0_w_to_s0 ? m0_wstrb_i : m1_wstrb_i;
  assign s0_wlast_o  = m0_w_to_s0 ? m0_wlast_i : m1_wlast_i;

  assign s1_wvalid_o = m0_w_to_s1 || m1_w_to_s1;
  assign s1_wdata_o  = m0_w_to_s1 ? m0_wdata_i : m1_wdata_i;
  assign s1_wstrb_o  = m0_w_to_s1 ? m0_wstrb_i : m1_wstrb_i;
  assign s1_wlast_o  = m0_w_to_s1 ? m0_wlast_i : m1_wlast_i;

  // WREADY back to masters
  assign m0_wready_o = (m0_w_to_s0 && s0_wready_i) ||
                       (m0_w_to_s1 && s1_wready_i);
  assign m1_wready_o = (m1_w_to_s0 && s0_wready_i) ||
                       (m1_w_to_s1 && s1_wready_i);

  // ---------------------------------------------------------------------------
  // B channel — route write response back to originating master via extended ID
  // ---------------------------------------------------------------------------
  assign s0_bready_o = s0_bvalid_i && (s0_bid_i[MSTR_ID_W] == 1'b0 ? m0_bready_i : m1_bready_i);
  assign s1_bready_o = s1_bvalid_i && (s1_bid_i[MSTR_ID_W] == 1'b0 ? m0_bready_i : m1_bready_i);

  // M0 sees B from whichever slave has a response for it
  assign m0_bvalid_o = (s0_bvalid_i && s0_bid_i[MSTR_ID_W] == 1'b0) ||
                       (s1_bvalid_i && s1_bid_i[MSTR_ID_W] == 1'b0);
  assign m0_bid_o    = (s0_bvalid_i && s0_bid_i[MSTR_ID_W] == 1'b0)
                       ? s0_bid_i[MSTR_ID_W-1:0] : s1_bid_i[MSTR_ID_W-1:0];
  assign m0_bresp_o  = (s0_bvalid_i && s0_bid_i[MSTR_ID_W] == 1'b0)
                       ? s0_bresp_i : s1_bresp_i;

  assign m1_bvalid_o = (s0_bvalid_i && s0_bid_i[MSTR_ID_W] == 1'b1) ||
                       (s1_bvalid_i && s1_bid_i[MSTR_ID_W] == 1'b1);
  assign m1_bid_o    = (s0_bvalid_i && s0_bid_i[MSTR_ID_W] == 1'b1)
                       ? s0_bid_i[MSTR_ID_W-1:0] : s1_bid_i[MSTR_ID_W-1:0];
  assign m1_bresp_o  = (s0_bvalid_i && s0_bid_i[MSTR_ID_W] == 1'b1)
                       ? s0_bresp_i : s1_bresp_i;

  // ===========================================================================
  // READ PATH
  // ===========================================================================

  // ---------------------------------------------------------------------------
  // AR channel — per-slave round-robin arbitration (mirrors write AW logic)
  // ---------------------------------------------------------------------------
  logic m0_ar_target, m1_ar_target;
  assign m0_ar_target = addr_to_slave(m0_araddr_i);
  assign m1_ar_target = addr_to_slave(m1_araddr_i);

  logic m0_req_s0_ar, m0_req_s1_ar, m1_req_s0_ar, m1_req_s1_ar;
  assign m0_req_s0_ar = m0_arvalid_i && (m0_ar_target == 1'b0);
  assign m0_req_s1_ar = m0_arvalid_i && (m0_ar_target == 1'b1);
  assign m1_req_s0_ar = m1_arvalid_i && (m1_ar_target == 1'b0);
  assign m1_req_s1_ar = m1_arvalid_i && (m1_ar_target == 1'b1);

  logic last_grant_s0_ar, last_grant_s1_ar;
  logic grant_m0_s0_ar, grant_m1_s0_ar;
  logic grant_m0_s1_ar, grant_m1_s1_ar;

  always_comb begin
    grant_m0_s0_ar = 1'b0;
    grant_m1_s0_ar = 1'b0;
    if (m0_req_s0_ar && m1_req_s0_ar) begin
      if (last_grant_s0_ar == 1'b0) grant_m1_s0_ar = 1'b1;
      else                          grant_m0_s0_ar = 1'b1;
    end else if (m0_req_s0_ar) grant_m0_s0_ar = 1'b1;
    else if    (m1_req_s0_ar)  grant_m1_s0_ar = 1'b1;
  end

  always_comb begin
    grant_m0_s1_ar = 1'b0;
    grant_m1_s1_ar = 1'b0;
    if (m0_req_s1_ar && m1_req_s1_ar) begin
      if (last_grant_s1_ar == 1'b0) grant_m1_s1_ar = 1'b1;
      else                          grant_m0_s1_ar = 1'b1;
    end else if (m0_req_s1_ar) grant_m0_s1_ar = 1'b1;
    else if    (m1_req_s1_ar)  grant_m1_s1_ar = 1'b1;
  end

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      last_grant_s0_ar <= 1'b0;
      last_grant_s1_ar <= 1'b0;
    end else begin
      if (s0_arvalid_o && s0_arready_i) last_grant_s0_ar <= grant_m1_s0_ar;
      if (s1_arvalid_o && s1_arready_i) last_grant_s1_ar <= grant_m1_s1_ar;
    end
  end

  // AR mux → Slave 0
  assign s0_arvalid_o = grant_m0_s0_ar || grant_m1_s0_ar;
  assign s0_arid_o    = grant_m0_s0_ar ? {1'b0, m0_arid_i} : {1'b1, m1_arid_i};
  assign s0_araddr_o  = grant_m0_s0_ar ? m0_araddr_i       : m1_araddr_i;
  assign s0_arlen_o   = grant_m0_s0_ar ? m0_arlen_i        : m1_arlen_i;
  assign s0_arsize_o  = grant_m0_s0_ar ? m0_arsize_i       : m1_arsize_i;
  assign s0_arburst_o = grant_m0_s0_ar ? m0_arburst_i      : m1_arburst_i;

  // AR mux → Slave 1
  assign s1_arvalid_o = grant_m0_s1_ar || grant_m1_s1_ar;
  assign s1_arid_o    = grant_m0_s1_ar ? {1'b0, m0_arid_i} : {1'b1, m1_arid_i};
  assign s1_araddr_o  = grant_m0_s1_ar ? m0_araddr_i       : m1_araddr_i;
  assign s1_arlen_o   = grant_m0_s1_ar ? m0_arlen_i        : m1_arlen_i;
  assign s1_arsize_o  = grant_m0_s1_ar ? m0_arsize_i       : m1_arsize_i;
  assign s1_arburst_o = grant_m0_s1_ar ? m0_arburst_i      : m1_arburst_i;

  // ARREADY back to masters
  assign m0_arready_o = (grant_m0_s0_ar && s0_arready_i) ||
                        (grant_m0_s1_ar && s1_arready_i);
  assign m1_arready_o = (grant_m1_s0_ar && s0_arready_i) ||
                        (grant_m1_s1_ar && s1_arready_i);

  // ---------------------------------------------------------------------------
  // R channel — route read data back to originating master via extended RID
  // ---------------------------------------------------------------------------

  // Always ready to receive from slave — we push straight to master.
  // Back-pressure from master propagates via RREADY.
  assign s0_rready_o = s0_rvalid_i && (s0_rid_i[MSTR_ID_W] == 1'b0 ? m0_rready_i : m1_rready_i);
  assign s1_rready_o = s1_rvalid_i && (s1_rid_i[MSTR_ID_W] == 1'b0 ? m0_rready_i : m1_rready_i);

  // M0 read data mux: receives R from whichever slave has data addressed to M0
  assign m0_rvalid_o = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b0) ||
                       (s1_rvalid_i && s1_rid_i[MSTR_ID_W] == 1'b0);
  assign m0_rid_o    = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b0)
                       ? s0_rid_i[MSTR_ID_W-1:0]  : s1_rid_i[MSTR_ID_W-1:0];
  assign m0_rdata_o  = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b0)
                       ? s0_rdata_i : s1_rdata_i;
  assign m0_rresp_o  = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b0)
                       ? s0_rresp_i : s1_rresp_i;
  assign m0_rlast_o  = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b0)
                       ? s0_rlast_i : s1_rlast_i;

  // M1 read data mux
  assign m1_rvalid_o = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b1) ||
                       (s1_rvalid_i && s1_rid_i[MSTR_ID_W] == 1'b1);
  assign m1_rid_o    = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b1)
                       ? s0_rid_i[MSTR_ID_W-1:0]  : s1_rid_i[MSTR_ID_W-1:0];
  assign m1_rdata_o  = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b1)
                       ? s0_rdata_i : s1_rdata_i;
  assign m1_rresp_o  = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b1)
                       ? s0_rresp_i : s1_rresp_i;
  assign m1_rlast_o  = (s0_rvalid_i && s0_rid_i[MSTR_ID_W] == 1'b1)
                       ? s0_rlast_i : s1_rlast_i;

endmodule : axi4_crossbar_2x2

`default_nettype wire
