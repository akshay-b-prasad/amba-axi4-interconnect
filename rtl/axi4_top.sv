// =============================================================================
// AXI4 Interconnect — Top-Level Integration
// =============================================================================
// Instantiates 2 AXI4 Masters, a 2×2 non-blocking crossbar, and 2 AXI4 Slave
// SRAM controllers.
//
// Memory Map
// ──────────
//  Slave 0 SRAM : 0x0000_0000 – 0x0000_FFFF  (64 KB)
//  Slave 1 SRAM : 0x0001_0000 – 0x0001_FFFF  (64 KB)
//
// Master IDs (4-bit on master port, extended to 5-bit on slave port)
//  Master 0 extended IDs: 0b0_xxxx   (bit[4] = 0)
//  Master 1 extended IDs: 0b1_xxxx   (bit[4] = 1)
//
// Clocking
//  Single clock domain.  aresetn is an active-low synchronous reset.
// =============================================================================

`default_nettype none

module axi4_top #(
  parameter int DATA_WIDTH = 32,
  parameter int ADDR_WIDTH = 32
) (
  input  logic aclk,
  input  logic aresetn,

  // ── Master 0 command interface (write) ────────────────────────────────────
  input  logic                    m0_wr_req_i,
  output logic                    m0_wr_grant_o,
  input  logic [ADDR_WIDTH-1:0]   m0_wr_addr_i,
  input  logic [7:0]              m0_wr_len_i,
  input  logic [2:0]              m0_wr_size_i,
  input  logic [1:0]              m0_wr_burst_i,
  input  logic [3:0]              m0_wr_id_i,
  input  logic [DATA_WIDTH-1:0]   m0_wr_data_i,
  input  logic [DATA_WIDTH/8-1:0] m0_wr_strb_i,
  input  logic                    m0_wr_data_valid_i,
  output logic                    m0_wr_data_ready_o,
  output logic                    m0_wr_done_o,
  output logic [1:0]              m0_wr_resp_o,

  // ── Master 0 command interface (read) ─────────────────────────────────────
  input  logic                    m0_rd_req_i,
  output logic                    m0_rd_grant_o,
  input  logic [ADDR_WIDTH-1:0]   m0_rd_addr_i,
  input  logic [7:0]              m0_rd_len_i,
  input  logic [2:0]              m0_rd_size_i,
  input  logic [1:0]              m0_rd_burst_i,
  input  logic [3:0]              m0_rd_id_i,
  output logic [DATA_WIDTH-1:0]   m0_rd_data_o,
  output logic [3:0]              m0_rd_id_o,
  output logic                    m0_rd_data_valid_o,
  output logic                    m0_rd_data_last_o,
  input  logic                    m0_rd_data_ready_i,

  // ── Master 1 command interface (write) ────────────────────────────────────
  input  logic                    m1_wr_req_i,
  output logic                    m1_wr_grant_o,
  input  logic [ADDR_WIDTH-1:0]   m1_wr_addr_i,
  input  logic [7:0]              m1_wr_len_i,
  input  logic [2:0]              m1_wr_size_i,
  input  logic [1:0]              m1_wr_burst_i,
  input  logic [3:0]              m1_wr_id_i,
  input  logic [DATA_WIDTH-1:0]   m1_wr_data_i,
  input  logic [DATA_WIDTH/8-1:0] m1_wr_strb_i,
  input  logic                    m1_wr_data_valid_i,
  output logic                    m1_wr_data_ready_o,
  output logic                    m1_wr_done_o,
  output logic [1:0]              m1_wr_resp_o,

  // ── Master 1 command interface (read) ─────────────────────────────────────
  input  logic                    m1_rd_req_i,
  output logic                    m1_rd_grant_o,
  input  logic [ADDR_WIDTH-1:0]   m1_rd_addr_i,
  input  logic [7:0]              m1_rd_len_i,
  input  logic [2:0]              m1_rd_size_i,
  input  logic [1:0]              m1_rd_burst_i,
  input  logic [3:0]              m1_rd_id_i,
  output logic [DATA_WIDTH-1:0]   m1_rd_data_o,
  output logic [3:0]              m1_rd_id_o,
  output logic                    m1_rd_data_valid_o,
  output logic                    m1_rd_data_last_o,
  input  logic                    m1_rd_data_ready_i
);

  localparam int MSTR_ID_W = 4;
  localparam int SLV_ID_W  = MSTR_ID_W + 1;  // Extended by crossbar

  // ===========================================================================
  // Master 0 → Crossbar wire bundle
  // ===========================================================================
  logic [MSTR_ID_W-1:0]   m0_awid,   m0_arid;
  logic [ADDR_WIDTH-1:0]  m0_awaddr, m0_araddr;
  logic [7:0]             m0_awlen,  m0_arlen;
  logic [2:0]             m0_awsize, m0_arsize;
  logic [1:0]             m0_awburst,m0_arburst;
  logic                   m0_awvalid,m0_arvalid;
  logic                   m0_awready,m0_arready;
  logic [DATA_WIDTH-1:0]  m0_wdata,  m0_rdata;
  logic [DATA_WIDTH/8-1:0]m0_wstrb;
  logic                   m0_wlast,  m0_rlast;
  logic                   m0_wvalid, m0_rvalid;
  logic                   m0_wready, m0_rready;
  logic [MSTR_ID_W-1:0]  m0_bid,    m0_rid;
  logic [1:0]             m0_bresp,  m0_rresp;
  logic                   m0_bvalid, m0_rready_out;
  logic                   m0_bready;

  // ===========================================================================
  // Master 1 → Crossbar wire bundle
  // ===========================================================================
  logic [MSTR_ID_W-1:0]   m1_awid,   m1_arid;
  logic [ADDR_WIDTH-1:0]  m1_awaddr, m1_araddr;
  logic [7:0]             m1_awlen,  m1_arlen;
  logic [2:0]             m1_awsize, m1_arsize;
  logic [1:0]             m1_awburst,m1_arburst;
  logic                   m1_awvalid,m1_arvalid;
  logic                   m1_awready,m1_arready;
  logic [DATA_WIDTH-1:0]  m1_wdata,  m1_rdata;
  logic [DATA_WIDTH/8-1:0]m1_wstrb;
  logic                   m1_wlast,  m1_rlast;
  logic                   m1_wvalid, m1_rvalid;
  logic                   m1_wready, m1_rready;
  logic [MSTR_ID_W-1:0]  m1_bid,    m1_rid;
  logic [1:0]             m1_bresp,  m1_rresp;
  logic                   m1_bvalid;
  logic                   m1_bready;

  // ===========================================================================
  // Crossbar → Slave 0 wire bundle
  // ===========================================================================
  logic [SLV_ID_W-1:0]   s0_awid,  s0_arid;
  logic [ADDR_WIDTH-1:0] s0_awaddr,s0_araddr;
  logic [7:0]            s0_awlen, s0_arlen;
  logic [2:0]            s0_awsize,s0_arsize;
  logic [1:0]            s0_awburst,s0_arburst;
  logic                  s0_awvalid,s0_arvalid;
  logic                  s0_awready,s0_arready;
  logic [DATA_WIDTH-1:0] s0_wdata, s0_rdata;
  logic [DATA_WIDTH/8-1:0] s0_wstrb;
  logic                  s0_wlast, s0_rlast;
  logic                  s0_wvalid,s0_rvalid;
  logic                  s0_wready,s0_rready;
  logic [SLV_ID_W-1:0]  s0_bid,   s0_rid;
  logic [1:0]            s0_bresp, s0_rresp;
  logic                  s0_bvalid,s0_bready;

  // ===========================================================================
  // Crossbar → Slave 1 wire bundle
  // ===========================================================================
  logic [SLV_ID_W-1:0]   s1_awid,  s1_arid;
  logic [ADDR_WIDTH-1:0] s1_awaddr,s1_araddr;
  logic [7:0]            s1_awlen, s1_arlen;
  logic [2:0]            s1_awsize,s1_arsize;
  logic [1:0]            s1_awburst,s1_arburst;
  logic                  s1_awvalid,s1_arvalid;
  logic                  s1_awready,s1_arready;
  logic [DATA_WIDTH-1:0] s1_wdata, s1_rdata;
  logic [DATA_WIDTH/8-1:0] s1_wstrb;
  logic                  s1_wlast, s1_rlast;
  logic                  s1_wvalid,s1_rvalid;
  logic                  s1_wready,s1_rready;
  logic [SLV_ID_W-1:0]  s1_bid,   s1_rid;
  logic [1:0]            s1_bresp, s1_rresp;
  logic                  s1_bvalid,s1_bready;

  // ===========================================================================
  // Master 0
  // ===========================================================================
  axi4_master #(
    .DATA_WIDTH      (DATA_WIDTH),
    .ADDR_WIDTH      (ADDR_WIDTH),
    .ID_WIDTH        (MSTR_ID_W),
    .MAX_OUTSTANDING (4)
  ) u_master0 (
    .aclk            (aclk),
    .aresetn         (aresetn),
    .m_awid_o        (m0_awid),
    .m_awaddr_o      (m0_awaddr),
    .m_awlen_o       (m0_awlen),
    .m_awsize_o      (m0_awsize),
    .m_awburst_o     (m0_awburst),
    .m_awvalid_o     (m0_awvalid),
    .m_awready_i     (m0_awready),
    .m_wdata_o       (m0_wdata),
    .m_wstrb_o       (m0_wstrb),
    .m_wlast_o       (m0_wlast),
    .m_wvalid_o      (m0_wvalid),
    .m_wready_i      (m0_wready),
    .m_bid_i         (m0_bid),
    .m_bresp_i       (m0_bresp),
    .m_bvalid_i      (m0_bvalid),
    .m_bready_o      (m0_bready),
    .m_arid_o        (m0_arid),
    .m_araddr_o      (m0_araddr),
    .m_arlen_o       (m0_arlen),
    .m_arsize_o      (m0_arsize),
    .m_arburst_o     (m0_arburst),
    .m_arvalid_o     (m0_arvalid),
    .m_arready_i     (m0_arready),
    .m_rid_i         (m0_rid),
    .m_rdata_i       (m0_rdata),
    .m_rresp_i       (m0_rresp),
    .m_rlast_i       (m0_rlast),
    .m_rvalid_i      (m0_rvalid),
    .m_rready_o      (m0_rready),
    .wr_req_i        (m0_wr_req_i),
    .wr_grant_o      (m0_wr_grant_o),
    .wr_addr_i       (m0_wr_addr_i),
    .wr_len_i        (m0_wr_len_i),
    .wr_size_i       (m0_wr_size_i),
    .wr_burst_i      (m0_wr_burst_i),
    .wr_id_i         (m0_wr_id_i),
    .wr_data_i       (m0_wr_data_i),
    .wr_strb_i       (m0_wr_strb_i),
    .wr_data_valid_i (m0_wr_data_valid_i),
    .wr_data_ready_o (m0_wr_data_ready_o),
    .wr_done_o       (m0_wr_done_o),
    .wr_resp_o       (m0_wr_resp_o),
    .rd_req_i        (m0_rd_req_i),
    .rd_grant_o      (m0_rd_grant_o),
    .rd_addr_i       (m0_rd_addr_i),
    .rd_len_i        (m0_rd_len_i),
    .rd_size_i       (m0_rd_size_i),
    .rd_burst_i      (m0_rd_burst_i),
    .rd_id_i         (m0_rd_id_i),
    .rd_data_o       (m0_rd_data_o),
    .rd_id_o         (m0_rd_id_o),
    .rd_data_valid_o (m0_rd_data_valid_o),
    .rd_data_last_o  (m0_rd_data_last_o),
    .rd_data_ready_i (m0_rd_data_ready_i)
  );

  // ===========================================================================
  // Master 1
  // ===========================================================================
  axi4_master #(
    .DATA_WIDTH      (DATA_WIDTH),
    .ADDR_WIDTH      (ADDR_WIDTH),
    .ID_WIDTH        (MSTR_ID_W),
    .MAX_OUTSTANDING (4)
  ) u_master1 (
    .aclk            (aclk),
    .aresetn         (aresetn),
    .m_awid_o        (m1_awid),
    .m_awaddr_o      (m1_awaddr),
    .m_awlen_o       (m1_awlen),
    .m_awsize_o      (m1_awsize),
    .m_awburst_o     (m1_awburst),
    .m_awvalid_o     (m1_awvalid),
    .m_awready_i     (m1_awready),
    .m_wdata_o       (m1_wdata),
    .m_wstrb_o       (m1_wstrb),
    .m_wlast_o       (m1_wlast),
    .m_wvalid_o      (m1_wvalid),
    .m_wready_i      (m1_wready),
    .m_bid_i         (m1_bid),
    .m_bresp_i       (m1_bresp),
    .m_bvalid_i      (m1_bvalid),
    .m_bready_o      (m1_bready),
    .m_arid_o        (m1_arid),
    .m_araddr_o      (m1_araddr),
    .m_arlen_o       (m1_arlen),
    .m_arsize_o      (m1_arsize),
    .m_arburst_o     (m1_arburst),
    .m_arvalid_o     (m1_arvalid),
    .m_arready_i     (m1_arready),
    .m_rid_i         (m1_rid),
    .m_rdata_i       (m1_rdata),
    .m_rresp_i       (m1_rresp),
    .m_rlast_i       (m1_rlast),
    .m_rvalid_i      (m1_rvalid),
    .m_rready_o      (m1_rready),
    .wr_req_i        (m1_wr_req_i),
    .wr_grant_o      (m1_wr_grant_o),
    .wr_addr_i       (m1_wr_addr_i),
    .wr_len_i        (m1_wr_len_i),
    .wr_size_i       (m1_wr_size_i),
    .wr_burst_i      (m1_wr_burst_i),
    .wr_id_i         (m1_wr_id_i),
    .wr_data_i       (m1_wr_data_i),
    .wr_strb_i       (m1_wr_strb_i),
    .wr_data_valid_i (m1_wr_data_valid_i),
    .wr_data_ready_o (m1_wr_data_ready_o),
    .wr_done_o       (m1_wr_done_o),
    .wr_resp_o       (m1_wr_resp_o),
    .rd_req_i        (m1_rd_req_i),
    .rd_grant_o      (m1_rd_grant_o),
    .rd_addr_i       (m1_rd_addr_i),
    .rd_len_i        (m1_rd_len_i),
    .rd_size_i       (m1_rd_size_i),
    .rd_burst_i      (m1_rd_burst_i),
    .rd_id_i         (m1_rd_id_i),
    .rd_data_o       (m1_rd_data_o),
    .rd_id_o         (m1_rd_id_o),
    .rd_data_valid_o (m1_rd_data_valid_o),
    .rd_data_last_o  (m1_rd_data_last_o),
    .rd_data_ready_i (m1_rd_data_ready_i)
  );

  // ===========================================================================
  // 2×2 Non-Blocking Crossbar
  // ===========================================================================
  axi4_crossbar_2x2 #(
    .MSTR_ID_W  (MSTR_ID_W),
    .DATA_WIDTH (DATA_WIDTH),
    .ADDR_WIDTH (ADDR_WIDTH),
    .S0_BASE    (32'h0000_0000),
    .S0_SIZE    (32'h0001_0000),
    .S1_BASE    (32'h0001_0000),
    .S1_SIZE    (32'h0001_0000)
  ) u_xbar (
    .aclk         (aclk),
    .aresetn      (aresetn),
    // Master 0
    .m0_awid_i    (m0_awid),    .m0_awaddr_i  (m0_awaddr),
    .m0_awlen_i   (m0_awlen),   .m0_awsize_i  (m0_awsize),
    .m0_awburst_i (m0_awburst), .m0_awvalid_i (m0_awvalid),
    .m0_awready_o (m0_awready),
    .m0_wdata_i   (m0_wdata),   .m0_wstrb_i   (m0_wstrb),
    .m0_wlast_i   (m0_wlast),   .m0_wvalid_i  (m0_wvalid),
    .m0_wready_o  (m0_wready),
    .m0_bid_o     (m0_bid),     .m0_bresp_o   (m0_bresp),
    .m0_bvalid_o  (m0_bvalid),  .m0_bready_i  (m0_bready),
    .m0_arid_i    (m0_arid),    .m0_araddr_i  (m0_araddr),
    .m0_arlen_i   (m0_arlen),   .m0_arsize_i  (m0_arsize),
    .m0_arburst_i (m0_arburst), .m0_arvalid_i (m0_arvalid),
    .m0_arready_o (m0_arready),
    .m0_rid_o     (m0_rid),     .m0_rdata_o   (m0_rdata),
    .m0_rresp_o   (m0_rresp),   .m0_rlast_o   (m0_rlast),
    .m0_rvalid_o  (m0_rvalid),  .m0_rready_i  (m0_rready),
    // Master 1
    .m1_awid_i    (m1_awid),    .m1_awaddr_i  (m1_awaddr),
    .m1_awlen_i   (m1_awlen),   .m1_awsize_i  (m1_awsize),
    .m1_awburst_i (m1_awburst), .m1_awvalid_i (m1_awvalid),
    .m1_awready_o (m1_awready),
    .m1_wdata_i   (m1_wdata),   .m1_wstrb_i   (m1_wstrb),
    .m1_wlast_i   (m1_wlast),   .m1_wvalid_i  (m1_wvalid),
    .m1_wready_o  (m1_wready),
    .m1_bid_o     (m1_bid),     .m1_bresp_o   (m1_bresp),
    .m1_bvalid_o  (m1_bvalid),  .m1_bready_i  (m1_bready),
    .m1_arid_i    (m1_arid),    .m1_araddr_i  (m1_araddr),
    .m1_arlen_i   (m1_arlen),   .m1_arsize_i  (m1_arsize),
    .m1_arburst_i (m1_arburst), .m1_arvalid_i (m1_arvalid),
    .m1_arready_o (m1_arready),
    .m1_rid_o     (m1_rid),     .m1_rdata_o   (m1_rdata),
    .m1_rresp_o   (m1_rresp),   .m1_rlast_o   (m1_rlast),
    .m1_rvalid_o  (m1_rvalid),  .m1_rready_i  (m1_rready),
    // Slave 0
    .s0_awid_o    (s0_awid),    .s0_awaddr_o  (s0_awaddr),
    .s0_awlen_o   (s0_awlen),   .s0_awsize_o  (s0_awsize),
    .s0_awburst_o (s0_awburst), .s0_awvalid_o (s0_awvalid),
    .s0_awready_i (s0_awready),
    .s0_wdata_o   (s0_wdata),   .s0_wstrb_o   (s0_wstrb),
    .s0_wlast_o   (s0_wlast),   .s0_wvalid_o  (s0_wvalid),
    .s0_wready_i  (s0_wready),
    .s0_bid_i     (s0_bid),     .s0_bresp_i   (s0_bresp),
    .s0_bvalid_i  (s0_bvalid),  .s0_bready_o  (s0_bready),
    .s0_arid_o    (s0_arid),    .s0_araddr_o  (s0_araddr),
    .s0_arlen_o   (s0_arlen),   .s0_arsize_o  (s0_arsize),
    .s0_arburst_o (s0_arburst), .s0_arvalid_o (s0_arvalid),
    .s0_arready_i (s0_arready),
    .s0_rid_i     (s0_rid),     .s0_rdata_i   (s0_rdata),
    .s0_rresp_i   (s0_rresp),   .s0_rlast_i   (s0_rlast),
    .s0_rvalid_i  (s0_rvalid),  .s0_rready_o  (s0_rready),
    // Slave 1
    .s1_awid_o    (s1_awid),    .s1_awaddr_o  (s1_awaddr),
    .s1_awlen_o   (s1_awlen),   .s1_awsize_o  (s1_awsize),
    .s1_awburst_o (s1_awburst), .s1_awvalid_o (s1_awvalid),
    .s1_awready_i (s1_awready),
    .s1_wdata_o   (s1_wdata),   .s1_wstrb_o   (s1_wstrb),
    .s1_wlast_o   (s1_wlast),   .s1_wvalid_o  (s1_wvalid),
    .s1_wready_i  (s1_wready),
    .s1_bid_i     (s1_bid),     .s1_bresp_i   (s1_bresp),
    .s1_bvalid_i  (s1_bvalid),  .s1_bready_o  (s1_bready),
    .s1_arid_o    (s1_arid),    .s1_araddr_o  (s1_araddr),
    .s1_arlen_o   (s1_arlen),   .s1_arsize_o  (s1_arsize),
    .s1_arburst_o (s1_arburst), .s1_arvalid_o (s1_arvalid),
    .s1_arready_i (s1_arready),
    .s1_rid_i     (s1_rid),     .s1_rdata_i   (s1_rdata),
    .s1_rresp_i   (s1_rresp),   .s1_rlast_i   (s1_rlast),
    .s1_rvalid_i  (s1_rvalid),  .s1_rready_o  (s1_rready)
  );

  // ===========================================================================
  // Slave 0 — 64 KB SRAM at 0x0000_0000
  // ===========================================================================
  axi4_slave #(
    .DATA_WIDTH     (DATA_WIDTH),
    .ADDR_WIDTH     (ADDR_WIDTH),
    .ID_WIDTH       (SLV_ID_W),
    .SRAM_DEPTH     (16384),  // 16 K × 32-bit words = 64 KB
    .WR_OUTSTANDING (4),
    .RD_OUTSTANDING (4)
  ) u_slave0 (
    .aclk        (aclk),
    .aresetn     (aresetn),
    .s_awid_i    (s0_awid),   .s_awaddr_i  (s0_awaddr),
    .s_awlen_i   (s0_awlen),  .s_awsize_i  (s0_awsize),
    .s_awburst_i (s0_awburst),.s_awvalid_i (s0_awvalid),
    .s_awready_o (s0_awready),
    .s_wdata_i   (s0_wdata),  .s_wstrb_i   (s0_wstrb),
    .s_wlast_i   (s0_wlast),  .s_wvalid_i  (s0_wvalid),
    .s_wready_o  (s0_wready),
    .s_bid_o     (s0_bid),    .s_bresp_o   (s0_bresp),
    .s_bvalid_o  (s0_bvalid), .s_bready_i  (s0_bready),
    .s_arid_i    (s0_arid),   .s_araddr_i  (s0_araddr),
    .s_arlen_i   (s0_arlen),  .s_arsize_i  (s0_arsize),
    .s_arburst_i (s0_arburst),.s_arvalid_i (s0_arvalid),
    .s_arready_o (s0_arready),
    .s_rid_o     (s0_rid),    .s_rdata_o   (s0_rdata),
    .s_rresp_o   (s0_rresp),  .s_rlast_o   (s0_rlast),
    .s_rvalid_o  (s0_rvalid), .s_rready_i  (s0_rready)
  );

  // ===========================================================================
  // Slave 1 — 64 KB SRAM at 0x0001_0000
  // ===========================================================================
  axi4_slave #(
    .DATA_WIDTH     (DATA_WIDTH),
    .ADDR_WIDTH     (ADDR_WIDTH),
    .ID_WIDTH       (SLV_ID_W),
    .SRAM_DEPTH     (16384),
    .WR_OUTSTANDING (4),
    .RD_OUTSTANDING (4)
  ) u_slave1 (
    .aclk        (aclk),
    .aresetn     (aresetn),
    .s_awid_i    (s1_awid),   .s_awaddr_i  (s1_awaddr),
    .s_awlen_i   (s1_awlen),  .s_awsize_i  (s1_awsize),
    .s_awburst_i (s1_awburst),.s_awvalid_i (s1_awvalid),
    .s_awready_o (s1_awready),
    .s_wdata_i   (s1_wdata),  .s_wstrb_i   (s1_wstrb),
    .s_wlast_i   (s1_wlast),  .s_wvalid_i  (s1_wvalid),
    .s_wready_o  (s1_wready),
    .s_bid_o     (s1_bid),    .s_bresp_o   (s1_bresp),
    .s_bvalid_o  (s1_bvalid), .s_bready_i  (s1_bready),
    .s_arid_i    (s1_arid),   .s_araddr_i  (s1_araddr),
    .s_arlen_i   (s1_arlen),  .s_arsize_i  (s1_arsize),
    .s_arburst_i (s1_arburst),.s_arvalid_i (s1_arvalid),
    .s_arready_o (s1_arready),
    .s_rid_o     (s1_rid),    .s_rdata_o   (s1_rdata),
    .s_rresp_o   (s1_rresp),  .s_rlast_o   (s1_rlast),
    .s_rvalid_o  (s1_rvalid), .s_rready_i  (s1_rready)
  );

endmodule : axi4_top

`default_nettype wire
