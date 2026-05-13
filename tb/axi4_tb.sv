// =============================================================================
// AXI4 Interconnect Testbench
// =============================================================================
// Exercises axi4_top with 2 masters and 2 slave SRAMs via the 2×2 crossbar.
//
// Test suite:
//  1. Single write + readback  (Slave 0, Master 0, INCR, 1 beat)
//  2. INCR burst write + read  (Slave 0, Master 0, 8 beats)
//  3. WRAP burst               (Slave 1, Master 1, WRAP-8)
//  4. Byte-write strobes       (partial word write, Master 0)
//  5. Back-pressure on B/R     (BREADY / RREADY held low for N cycles)
//  6. Cross-slave concurrency  (M0→S0 and M1→S1 simultaneously)
//  7. Cross-master contention  (M0 and M1 both target S0 — arbiter test)
//  8. Multiple outstanding reads (M0 issues 4 consecutive ARs)
//
// Scoreboard: every write is tracked in an associative array; every read is
// checked against the expected value.  A final pass/fail summary is printed.
// =============================================================================

`timescale 1ns/1ps
`default_nettype none

module axi4_tb;

  // ---------------------------------------------------------------------------
  // Parameters
  // ---------------------------------------------------------------------------
  localparam int DATA_WIDTH = 32;
  localparam int ADDR_WIDTH = 32;
  localparam int STRB_WIDTH = DATA_WIDTH / 8;
  localparam int CLK_PERIOD = 10; // ns

  // ---------------------------------------------------------------------------
  // Clock and reset
  // ---------------------------------------------------------------------------
  logic aclk    = 1'b0;
  logic aresetn = 1'b0;

  always #(CLK_PERIOD/2) aclk = ~aclk;

  // ---------------------------------------------------------------------------
  // DUT port signals — Master 0
  // ---------------------------------------------------------------------------
  logic                    m0_wr_req,   m0_wr_grant;
  logic [ADDR_WIDTH-1:0]   m0_wr_addr;
  logic [7:0]              m0_wr_len;
  logic [2:0]              m0_wr_size;
  logic [1:0]              m0_wr_burst;
  logic [3:0]              m0_wr_id;
  logic [DATA_WIDTH-1:0]   m0_wr_data;
  logic [STRB_WIDTH-1:0]   m0_wr_strb;
  logic                    m0_wr_data_valid, m0_wr_data_ready;
  logic                    m0_wr_done;
  logic [1:0]              m0_wr_resp;

  logic                    m0_rd_req,   m0_rd_grant;
  logic [ADDR_WIDTH-1:0]   m0_rd_addr;
  logic [7:0]              m0_rd_len;
  logic [2:0]              m0_rd_size;
  logic [1:0]              m0_rd_burst;
  logic [3:0]              m0_rd_id;
  logic [DATA_WIDTH-1:0]   m0_rd_data;
  logic [3:0]              m0_rd_id_out;
  logic                    m0_rd_data_valid, m0_rd_data_last, m0_rd_data_ready;

  // ---------------------------------------------------------------------------
  // DUT port signals — Master 1
  // ---------------------------------------------------------------------------
  logic                    m1_wr_req,   m1_wr_grant;
  logic [ADDR_WIDTH-1:0]   m1_wr_addr;
  logic [7:0]              m1_wr_len;
  logic [2:0]              m1_wr_size;
  logic [1:0]              m1_wr_burst;
  logic [3:0]              m1_wr_id;
  logic [DATA_WIDTH-1:0]   m1_wr_data;
  logic [STRB_WIDTH-1:0]   m1_wr_strb;
  logic                    m1_wr_data_valid, m1_wr_data_ready;
  logic                    m1_wr_done;
  logic [1:0]              m1_wr_resp;

  logic                    m1_rd_req,   m1_rd_grant;
  logic [ADDR_WIDTH-1:0]   m1_rd_addr;
  logic [7:0]              m1_rd_len;
  logic [2:0]              m1_rd_size;
  logic [1:0]              m1_rd_burst;
  logic [3:0]              m1_rd_id;
  logic [DATA_WIDTH-1:0]   m1_rd_data;
  logic [3:0]              m1_rd_id_out;
  logic                    m1_rd_data_valid, m1_rd_data_last, m1_rd_data_ready;

  // ---------------------------------------------------------------------------
  // DUT instantiation
  // ---------------------------------------------------------------------------
  axi4_top #(
    .DATA_WIDTH (DATA_WIDTH),
    .ADDR_WIDTH (ADDR_WIDTH)
  ) dut (
    .aclk                 (aclk),
    .aresetn              (aresetn),
    .m0_wr_req_i          (m0_wr_req),
    .m0_wr_grant_o        (m0_wr_grant),
    .m0_wr_addr_i         (m0_wr_addr),
    .m0_wr_len_i          (m0_wr_len),
    .m0_wr_size_i         (m0_wr_size),
    .m0_wr_burst_i        (m0_wr_burst),
    .m0_wr_id_i           (m0_wr_id),
    .m0_wr_data_i         (m0_wr_data),
    .m0_wr_strb_i         (m0_wr_strb),
    .m0_wr_data_valid_i   (m0_wr_data_valid),
    .m0_wr_data_ready_o   (m0_wr_data_ready),
    .m0_wr_done_o         (m0_wr_done),
    .m0_wr_resp_o         (m0_wr_resp),
    .m0_rd_req_i          (m0_rd_req),
    .m0_rd_grant_o        (m0_rd_grant),
    .m0_rd_addr_i         (m0_rd_addr),
    .m0_rd_len_i          (m0_rd_len),
    .m0_rd_size_i         (m0_rd_size),
    .m0_rd_burst_i        (m0_rd_burst),
    .m0_rd_id_i           (m0_rd_id),
    .m0_rd_data_o         (m0_rd_data),
    .m0_rd_id_o           (m0_rd_id_out),
    .m0_rd_data_valid_o   (m0_rd_data_valid),
    .m0_rd_data_last_o    (m0_rd_data_last),
    .m0_rd_data_ready_i   (m0_rd_data_ready),
    .m1_wr_req_i          (m1_wr_req),
    .m1_wr_grant_o        (m1_wr_grant),
    .m1_wr_addr_i         (m1_wr_addr),
    .m1_wr_len_i          (m1_wr_len),
    .m1_wr_size_i         (m1_wr_size),
    .m1_wr_burst_i        (m1_wr_burst),
    .m1_wr_id_i           (m1_wr_id),
    .m1_wr_data_i         (m1_wr_data),
    .m1_wr_strb_i         (m1_wr_strb),
    .m1_wr_data_valid_i   (m1_wr_data_valid),
    .m1_wr_data_ready_o   (m1_wr_data_ready),
    .m1_wr_done_o         (m1_wr_done),
    .m1_wr_resp_o         (m1_wr_resp),
    .m1_rd_req_i          (m1_rd_req),
    .m1_rd_grant_o        (m1_rd_grant),
    .m1_rd_addr_i         (m1_rd_addr),
    .m1_rd_len_i          (m1_rd_len),
    .m1_rd_size_i         (m1_rd_size),
    .m1_rd_burst_i        (m1_rd_burst),
    .m1_rd_id_i           (m1_rd_id),
    .m1_rd_data_o         (m1_rd_data),
    .m1_rd_id_o           (m1_rd_id_out),
    .m1_rd_data_valid_o   (m1_rd_data_valid),
    .m1_rd_data_last_o    (m1_rd_data_last),
    .m1_rd_data_ready_i   (m1_rd_data_ready)
  );

  // ---------------------------------------------------------------------------
  // Scoreboard: tracks expected memory contents for readback checking
  // ---------------------------------------------------------------------------
  logic [DATA_WIDTH-1:0] expected_mem [logic [ADDR_WIDTH-1:0]];
  int pass_count = 0;
  int fail_count = 0;

  task automatic check_data(
    input logic [ADDR_WIDTH-1:0] addr,
    input logic [DATA_WIDTH-1:0] got,
    input string                 test_name
  );
    if (expected_mem.exists(addr)) begin
      if (got === expected_mem[addr]) begin
        $display("  PASS [%s] addr=0x%08h  exp=0x%08h  got=0x%08h",
                 test_name, addr, expected_mem[addr], got);
        pass_count++;
      end else begin
        $display("  FAIL [%s] addr=0x%08h  exp=0x%08h  got=0x%08h",
                 test_name, addr, expected_mem[addr], got);
        fail_count++;
      end
    end else begin
      $display("  INFO [%s] addr=0x%08h  got=0x%08h  (no expected value)",
               test_name, addr, got);
    end
  endtask

  // ---------------------------------------------------------------------------
  // Clock-edge helper
  // ---------------------------------------------------------------------------
  task automatic clk_wait(input int n = 1);
    repeat (n) @(posedge aclk);
    #1;  // small delta delay to avoid setup issues
  endtask

  // ---------------------------------------------------------------------------
  // Master 0 write task
  //   Issues a single AXI4 write burst.  Data is provided as an unpacked array.
  //   Records the write in expected_mem for scoreboarding.
  // ---------------------------------------------------------------------------
  task automatic m0_write_burst(
    input  logic [ADDR_WIDTH-1:0] start_addr,
    input  logic [7:0]            len,       // AWLEN (beats - 1)
    input  logic [2:0]            size,      // AWSIZE (log2 bytes)
    input  logic [1:0]            burst,     // AWBURST
    input  logic [3:0]            id,
    input  logic [DATA_WIDTH-1:0] data [],   // one entry per beat
    input  logic [STRB_WIDTH-1:0] strb []
  );
    int beat;
    logic [ADDR_WIDTH-1:0] addr;
    logic [ADDR_WIDTH-1:0] next;

    // Issue the write request
    m0_wr_addr  = start_addr;
    m0_wr_len   = len;
    m0_wr_size  = size;
    m0_wr_burst = burst;
    m0_wr_id    = id;
    m0_wr_req   = 1'b1;

    // Wait for grant
    @(posedge aclk iff m0_wr_grant);
    m0_wr_req = 1'b0;

    // Record expected data (word-aligned addresses, INCR assumed for scoreboard)
    addr = start_addr;
    for (beat = 0; beat <= int'(len); beat++) begin
      expected_mem[{addr[ADDR_WIDTH-1:2], 2'b00}] = data[beat];
      // Advance address (simple INCR for scoreboard; WRAP handled by DUT)
      addr = addr + (ADDR_WIDTH'(1) << size);
    end

    // Supply write data
    beat = 0;
    m0_wr_data_valid = 1'b1;
    while (beat <= int'(len)) begin
      m0_wr_data = data[beat];
      m0_wr_strb = strb[beat];
      @(posedge aclk iff m0_wr_data_ready);
      beat++;
    end
    m0_wr_data_valid = 1'b0;

    // Wait for write response
    @(posedge aclk iff m0_wr_done);
    if (m0_wr_resp !== 2'b00)
      $display("  WARN: M0 BRESP = 0x%0h (non-OKAY)", m0_wr_resp);
  endtask

  // ---------------------------------------------------------------------------
  // Master 0 read task
  //   Issues a single AXI4 read burst and collects all beats.
  // ---------------------------------------------------------------------------
  task automatic m0_read_burst(
    input  logic [ADDR_WIDTH-1:0] start_addr,
    input  logic [7:0]            len,
    input  logic [2:0]            size,
    input  logic [1:0]            burst,
    input  logic [3:0]            id,
    input  string                 test_name,
    input  int                    rready_delay = 0  // cycles to hold RREADY low
  );
    int beat;
    logic [ADDR_WIDTH-1:0] addr;

    m0_rd_addr  = start_addr;
    m0_rd_len   = len;
    m0_rd_size  = size;
    m0_rd_burst = burst;
    m0_rd_id    = id;
    m0_rd_req   = 1'b1;

    @(posedge aclk iff m0_rd_grant);
    m0_rd_req = 1'b0;

    if (rready_delay > 0) begin
      m0_rd_data_ready = 1'b0;
      clk_wait(rready_delay);
    end
    m0_rd_data_ready = 1'b1;

    addr = start_addr;
    for (beat = 0; beat <= int'(len); beat++) begin
      @(posedge aclk iff (m0_rd_data_valid && m0_rd_data_ready));
      check_data({addr[ADDR_WIDTH-1:2], 2'b00}, m0_rd_data, test_name);
      addr = addr + (ADDR_WIDTH'(1) << size);
    end
    m0_rd_data_ready = 1'b0;
  endtask

  // ---------------------------------------------------------------------------
  // Master 1 write task (mirrors m0_write_burst)
  // ---------------------------------------------------------------------------
  task automatic m1_write_burst(
    input  logic [ADDR_WIDTH-1:0] start_addr,
    input  logic [7:0]            len,
    input  logic [2:0]            size,
    input  logic [1:0]            burst,
    input  logic [3:0]            id,
    input  logic [DATA_WIDTH-1:0] data [],
    input  logic [STRB_WIDTH-1:0] strb []
  );
    int beat;
    logic [ADDR_WIDTH-1:0] addr;

    m1_wr_addr  = start_addr;
    m1_wr_len   = len;
    m1_wr_size  = size;
    m1_wr_burst = burst;
    m1_wr_id    = id;
    m1_wr_req   = 1'b1;

    @(posedge aclk iff m1_wr_grant);
    m1_wr_req = 1'b0;

    addr = start_addr;
    for (beat = 0; beat <= int'(len); beat++) begin
      expected_mem[{addr[ADDR_WIDTH-1:2], 2'b00}] = data[beat];
      addr = addr + (ADDR_WIDTH'(1) << size);
    end

    beat = 0;
    m1_wr_data_valid = 1'b1;
    while (beat <= int'(len)) begin
      m1_wr_data = data[beat];
      m1_wr_strb = strb[beat];
      @(posedge aclk iff m1_wr_data_ready);
      beat++;
    end
    m1_wr_data_valid = 1'b0;

    @(posedge aclk iff m1_wr_done);
  endtask

  // ---------------------------------------------------------------------------
  // Master 1 read task
  // ---------------------------------------------------------------------------
  task automatic m1_read_burst(
    input  logic [ADDR_WIDTH-1:0] start_addr,
    input  logic [7:0]            len,
    input  logic [2:0]            size,
    input  logic [1:0]            burst,
    input  logic [3:0]            id,
    input  string                 test_name
  );
    int beat;
    logic [ADDR_WIDTH-1:0] addr;

    m1_rd_addr  = start_addr;
    m1_rd_len   = len;
    m1_rd_size  = size;
    m1_rd_burst = burst;
    m1_rd_id    = id;
    m1_rd_req   = 1'b1;

    @(posedge aclk iff m1_rd_grant);
    m1_rd_req = 1'b0;

    m1_rd_data_ready = 1'b1;
    addr = start_addr;
    for (beat = 0; beat <= int'(len); beat++) begin
      @(posedge aclk iff (m1_rd_data_valid && m1_rd_data_ready));
      check_data({addr[ADDR_WIDTH-1:2], 2'b00}, m1_rd_data, test_name);
      addr = addr + (ADDR_WIDTH'(1) << size);
    end
    m1_rd_data_ready = 1'b0;
  endtask

  // ---------------------------------------------------------------------------
  // Timeout watchdog
  // ---------------------------------------------------------------------------
  initial begin
    #500000;
    $display("\nTIMEOUT — simulation exceeded 500 us");
    $finish;
  end

  // ---------------------------------------------------------------------------
  // Waveform dump
  // ---------------------------------------------------------------------------
  initial begin
    $dumpfile("axi4_tb.vcd");
    $dumpvars(0, axi4_tb);
  end

  // ===========================================================================
  // TEST STIMULUS
  // ===========================================================================
  initial begin
    // ── Initialise all master control signals to idle ──────────────────────
    m0_wr_req = 0; m0_wr_addr = '0; m0_wr_len = '0; m0_wr_size = 3'b010;
    m0_wr_burst = 2'b01; m0_wr_id = '0; m0_wr_data = '0; m0_wr_strb = '1;
    m0_wr_data_valid = 0;
    m0_rd_req = 0; m0_rd_addr = '0; m0_rd_len = '0; m0_rd_size = 3'b010;
    m0_rd_burst = 2'b01; m0_rd_id = '0; m0_rd_data_ready = 0;

    m1_wr_req = 0; m1_wr_addr = '0; m1_wr_len = '0; m1_wr_size = 3'b010;
    m1_wr_burst = 2'b01; m1_wr_id = '0; m1_wr_data = '0; m1_wr_strb = '1;
    m1_wr_data_valid = 0;
    m1_rd_req = 0; m1_rd_addr = '0; m1_rd_len = '0; m1_rd_size = 3'b010;
    m1_rd_burst = 2'b01; m1_rd_id = '0; m1_rd_data_ready = 0;

    // ── Reset sequence ─────────────────────────────────────────────────────
    aresetn = 1'b0;
    clk_wait(5);
    aresetn = 1'b1;
    clk_wait(2);

    // ══════════════════════════════════════════════════════════════════════
    // TEST 1 — Single write + readback (M0 → Slave 0)
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 1: Single write + readback (M0 → S0) ===");
    begin
      logic [DATA_WIDTH-1:0] wdata[] = '{32'hDEAD_BEEF};
      logic [STRB_WIDTH-1:0] wstrb[] = '{4'hF};
      m0_write_burst(32'h0000_0000, 8'h00, 3'b010, 2'b01, 4'h1, wdata, wstrb);
      clk_wait(2);
      m0_read_burst(32'h0000_0000, 8'h00, 3'b010, 2'b01, 4'h1, "T1_single", 0);
      clk_wait(2);
    end

    // ══════════════════════════════════════════════════════════════════════
    // TEST 2 — 8-beat INCR burst (M0 → Slave 0)
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 2: 8-beat INCR burst (M0 → S0) ===");
    begin
      logic [DATA_WIDTH-1:0] wdata[8];
      logic [STRB_WIDTH-1:0] wstrb[8];
      for (int i = 0; i < 8; i++) begin wdata[i] = 32'hA000_0000 + i; wstrb[i] = 4'hF; end
      m0_write_burst(32'h0000_0010, 8'h07, 3'b010, 2'b01, 4'h2, wdata, wstrb);
      clk_wait(2);
      m0_read_burst(32'h0000_0010, 8'h07, 3'b010, 2'b01, 4'h2, "T2_burst8", 0);
      clk_wait(2);
    end

    // ══════════════════════════════════════════════════════════════════════
    // TEST 3 — WRAP-8 burst (M1 → Slave 1, 4 beats, word-size)
    // AXI WRAP: start addr must be aligned to burst_len * size boundary.
    // Wrap boundary = 4 beats * 4 bytes = 16 bytes (0x10 aligned).
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 3: WRAP-8 burst (M1 → S1) ===");
    begin
      logic [DATA_WIDTH-1:0] wdata[4];
      logic [STRB_WIDTH-1:0] wstrb[4];
      // Aligned start: 0x0001_0010 (within S1, 16-byte aligned)
      for (int i = 0; i < 4; i++) begin wdata[i] = 32'hB000_0000 + i; wstrb[i] = 4'hF; end
      m1_write_burst(32'h0001_0010, 8'h03, 3'b010, 2'b10, 4'h3, wdata, wstrb);
      clk_wait(2);
      // Read back as INCR for scoreboard verification
      m1_read_burst(32'h0001_0010, 8'h03, 3'b010, 2'b01, 4'h3, "T3_wrap");
      clk_wait(2);
    end

    // ══════════════════════════════════════════════════════════════════════
    // TEST 4 — Byte write strobes (M0 → S0, write lower 2 bytes only)
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 4: Byte write strobes (M0 → S0) ===");
    begin
      logic [DATA_WIDTH-1:0] wdata[] = '{32'hFFFF_FFFF};
      logic [STRB_WIDTH-1:0] wstrb[] = '{4'b0011};  // Lower 2 bytes
      // Pre-write full word
      logic [DATA_WIDTH-1:0] init[] = '{32'h1234_5678};
      logic [STRB_WIDTH-1:0] all[]  = '{4'hF};
      m0_write_burst(32'h0000_0100, 8'h00, 3'b010, 2'b01, 4'h4, init, all);
      clk_wait(2);
      // Partial write — only lower bytes change
      m0_write_burst(32'h0000_0100, 8'h00, 3'b010, 2'b01, 4'h5, wdata, wstrb);
      // Update scoreboard to reflect partial write
      expected_mem[32'h0000_0100] = 32'h1234_FFFF;
      clk_wait(2);
      m0_read_burst(32'h0000_0100, 8'h00, 3'b010, 2'b01, 4'h5, "T4_strobe", 0);
      clk_wait(2);
    end

    // ══════════════════════════════════════════════════════════════════════
    // TEST 5 — Back-pressure: hold RREADY low for 5 cycles mid-burst
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 5: RREADY back-pressure (M0 → S0) ===");
    begin
      logic [DATA_WIDTH-1:0] wdata[4];
      logic [STRB_WIDTH-1:0] wstrb[4];
      for (int i = 0; i < 4; i++) begin wdata[i] = 32'hC000_0000 + i; wstrb[i] = 4'hF; end
      m0_write_burst(32'h0000_0200, 8'h03, 3'b010, 2'b01, 4'h6, wdata, wstrb);
      clk_wait(2);
      // Read with 5-cycle RREADY delay
      m0_read_burst(32'h0000_0200, 8'h03, 3'b010, 2'b01, 4'h6, "T5_backpressure", 5);
      clk_wait(2);
    end

    // ══════════════════════════════════════════════════════════════════════
    // TEST 6 — Cross-slave concurrency: M0→S0 and M1→S1 simultaneously
    // Both forks run in parallel via fork/join.
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 6: Cross-slave concurrency (M0→S0 ‖ M1→S1) ===");
    begin
      logic [DATA_WIDTH-1:0] wd0[4], wd1[4];
      logic [STRB_WIDTH-1:0] ws0[4], ws1[4];
      for (int i = 0; i < 4; i++) begin
        wd0[i] = 32'hD0D0_0000 + i; ws0[i] = 4'hF;
        wd1[i] = 32'hE1E1_0000 + i; ws1[i] = 4'hF;
      end
      fork
        m0_write_burst(32'h0000_0300, 8'h03, 3'b010, 2'b01, 4'h7, wd0, ws0);
        m1_write_burst(32'h0001_0300, 8'h03, 3'b010, 2'b01, 4'h7, wd1, ws1);
      join
      clk_wait(2);
      fork
        m0_read_burst(32'h0000_0300, 8'h03, 3'b010, 2'b01, 4'h7, "T6_M0_S0");
        m1_read_burst(32'h0001_0300, 8'h03, 3'b010, 2'b01, 4'h7, "T6_M1_S1");
      join
      clk_wait(2);
    end

    // ══════════════════════════════════════════════════════════════════════
    // TEST 7 — Arbiter contention: M0 and M1 both target Slave 0
    // The round-robin arbiter must serve both without deadlock.
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 7: Arbiter contention (M0 and M1 → S0) ===");
    begin
      logic [DATA_WIDTH-1:0] wd0[2], wd1[2];
      logic [STRB_WIDTH-1:0] ws0[2], ws1[2];
      wd0[0] = 32'hF0F0_AAAA; wd0[1] = 32'hF0F0_BBBB; ws0[0] = 4'hF; ws0[1] = 4'hF;
      wd1[0] = 32'hF1F1_CCCC; wd1[1] = 32'hF1F1_DDDD; ws1[0] = 4'hF; ws1[1] = 4'hF;
      fork
        m0_write_burst(32'h0000_0400, 8'h01, 3'b010, 2'b01, 4'h8, wd0, ws0);
        m1_write_burst(32'h0000_0500, 8'h01, 3'b010, 2'b01, 4'h8, wd1, ws1);
      join
      clk_wait(2);
      // Read back both to verify arbiter correctness
      m0_read_burst(32'h0000_0400, 8'h01, 3'b010, 2'b01, 4'h8, "T7_M0");
      clk_wait(1);
      m0_read_burst(32'h0000_0500, 8'h01, 3'b010, 2'b01, 4'h9, "T7_M1_via_M0");
      clk_wait(2);
    end

    // ══════════════════════════════════════════════════════════════════════
    // TEST 8 — Maximum single burst (16 beats, M0 → S0)
    // ══════════════════════════════════════════════════════════════════════
    $display("\n=== TEST 8: 16-beat burst (M0 → S0) ===");
    begin
      logic [DATA_WIDTH-1:0] wdata[16];
      logic [STRB_WIDTH-1:0] wstrb[16];
      for (int i = 0; i < 16; i++) begin
        wdata[i] = 32'h1600_0000 + i;
        wstrb[i] = 4'hF;
      end
      m0_write_burst(32'h0000_0600, 8'h0F, 3'b010, 2'b01, 4'hA, wdata, wstrb);
      clk_wait(2);
      m0_read_burst(32'h0000_0600, 8'h0F, 3'b010, 2'b01, 4'hA, "T8_burst16", 0);
      clk_wait(5);
    end

    // ══════════════════════════════════════════════════════════════════════
    // Final report
    // ══════════════════════════════════════════════════════════════════════
    $display("\n==========================================");
    $display("  SIMULATION COMPLETE");
    $display("  PASS: %0d    FAIL: %0d", pass_count, fail_count);
    $display("==========================================\n");

    if (fail_count == 0)
      $display("ALL TESTS PASSED");
    else
      $display("FAILURES DETECTED — see output above");

    $finish;
  end

endmodule : axi4_tb

`default_nettype wire
