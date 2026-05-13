// =============================================================================
// AXI4 Full Protocol Interface
// =============================================================================
// Bundles all five AXI4 channels into a single parameterized interface.
// Modports enforce direction at instantiation: use .master() for initiators
// and .slave() for targets. Monitors get read-only access to all signals.
//
// Note: AXI4-Lite is a subset of this interface (AWLEN=0, AWBURST=INCR, etc.)
// =============================================================================

interface axi4_if #(
  parameter int DATA_WIDTH = 32,   // Must be 8, 16, 32, 64, 128, 256, 512, or 1024
  parameter int ADDR_WIDTH = 32,
  parameter int ID_WIDTH   = 4,
  parameter int USER_WIDTH = 1
) (
  input logic aclk,
  input logic aresetn  // Active-low synchronous reset
);

  localparam int STRB_WIDTH = DATA_WIDTH / 8;

  // --------------------------------------------------
  // Write Address Channel (AW)
  // --------------------------------------------------
  logic [ID_WIDTH-1:0]   awid;
  logic [ADDR_WIDTH-1:0] awaddr;
  logic [7:0]            awlen;     // Burst length: number of beats = AWLEN + 1
  logic [2:0]            awsize;    // Bytes per beat = 2^AWSIZE
  logic [1:0]            awburst;   // FIXED, INCR, or WRAP
  logic                  awlock;    // 0=Normal, 1=Exclusive
  logic [3:0]            awcache;
  logic [2:0]            awprot;
  logic [3:0]            awqos;
  logic [3:0]            awregion;
  logic [USER_WIDTH-1:0] awuser;
  logic                  awvalid;
  logic                  awready;

  // --------------------------------------------------
  // Write Data Channel (W)
  // --------------------------------------------------
  logic [DATA_WIDTH-1:0] wdata;
  logic [STRB_WIDTH-1:0] wstrb;    // Byte enable: 1 bit per byte lane
  logic                  wlast;    // Asserted on the final beat of a burst
  logic [USER_WIDTH-1:0] wuser;
  logic                  wvalid;
  logic                  wready;

  // --------------------------------------------------
  // Write Response Channel (B)
  // --------------------------------------------------
  logic [ID_WIDTH-1:0]   bid;
  logic [1:0]            bresp;    // OKAY, EXOKAY, SLVERR, or DECERR
  logic [USER_WIDTH-1:0] buser;
  logic                  bvalid;
  logic                  bready;

  // --------------------------------------------------
  // Read Address Channel (AR)
  // --------------------------------------------------
  logic [ID_WIDTH-1:0]   arid;
  logic [ADDR_WIDTH-1:0] araddr;
  logic [7:0]            arlen;
  logic [2:0]            arsize;
  logic [1:0]            arburst;
  logic                  arlock;
  logic [3:0]            arcache;
  logic [2:0]            arprot;
  logic [3:0]            arqos;
  logic [3:0]            arregion;
  logic [USER_WIDTH-1:0] aruser;
  logic                  arvalid;
  logic                  arready;

  // --------------------------------------------------
  // Read Data Channel (R)
  // --------------------------------------------------
  logic [ID_WIDTH-1:0]   rid;
  logic [DATA_WIDTH-1:0] rdata;
  logic [1:0]            rresp;
  logic                  rlast;
  logic [USER_WIDTH-1:0] ruser;
  logic                  rvalid;
  logic                  rready;

  // --------------------------------------------------
  // Modport: Master (transaction initiator)
  // --------------------------------------------------
  modport master (
    input  aclk, aresetn,
    // AW
    output awid, awaddr, awlen, awsize, awburst, awlock,
           awcache, awprot, awqos, awregion, awuser, awvalid,
    input  awready,
    // W
    output wdata, wstrb, wlast, wuser, wvalid,
    input  wready,
    // B
    input  bid, bresp, buser, bvalid,
    output bready,
    // AR
    output arid, araddr, arlen, arsize, arburst, arlock,
           arcache, arprot, arqos, arregion, aruser, arvalid,
    input  arready,
    // R
    input  rid, rdata, rresp, rlast, ruser, rvalid,
    output rready
  );

  // --------------------------------------------------
  // Modport: Slave (transaction target)
  // --------------------------------------------------
  modport slave (
    input  aclk, aresetn,
    // AW
    input  awid, awaddr, awlen, awsize, awburst, awlock,
           awcache, awprot, awqos, awregion, awuser, awvalid,
    output awready,
    // W
    input  wdata, wstrb, wlast, wuser, wvalid,
    output wready,
    // B
    output bid, bresp, buser, bvalid,
    input  bready,
    // AR
    input  arid, araddr, arlen, arsize, arburst, arlock,
           arcache, arprot, arqos, arregion, aruser, arvalid,
    output arready,
    // R
    output rid, rdata, rresp, rlast, ruser, rvalid,
    input  rready
  );

  // --------------------------------------------------
  // Modport: Monitor (read-only, for assertions/coverage)
  // --------------------------------------------------
  modport monitor (
    input  aclk, aresetn,
    input  awid, awaddr, awlen, awsize, awburst, awlock,
           awcache, awprot, awqos, awregion, awuser, awvalid, awready,
    input  wdata, wstrb, wlast, wuser, wvalid, wready,
    input  bid, bresp, buser, bvalid, bready,
    input  arid, araddr, arlen, arsize, arburst, arlock,
           arcache, arprot, arqos, arregion, aruser, arvalid, arready,
    input  rid, rdata, rresp, rlast, ruser, rvalid, rready
  );

endinterface : axi4_if
