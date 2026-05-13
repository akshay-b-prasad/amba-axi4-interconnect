// =============================================================================
// AXI4 Protocol Package
// =============================================================================
// Defines protocol-level types, enumerations, and helper functions used
// throughout the AXI4 interconnect design.
// =============================================================================

package axi4_pkg;

  // ---------------------------------------------------------------------------
  // Burst type encoding (AWBURST / ARBURST)
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    AXI_BURST_FIXED = 2'b00,  // Address is fixed for every beat
    AXI_BURST_INCR  = 2'b01,  // Address increments by transfer size each beat
    AXI_BURST_WRAP  = 2'b10   // Address wraps at a power-of-2 boundary
  } axi4_burst_e;

  // ---------------------------------------------------------------------------
  // Response encoding (BRESP / RRESP)
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    AXI_RESP_OKAY   = 2'b00,  // Normal access success
    AXI_RESP_EXOKAY = 2'b01,  // Exclusive access success
    AXI_RESP_SLVERR = 2'b10,  // Slave error
    AXI_RESP_DECERR = 2'b11   // Decode error (no slave mapped at address)
  } axi4_resp_e;

  // ---------------------------------------------------------------------------
  // Transfer size encoding (AWSIZE / ARSIZE)
  // Bytes per beat = 2^size. Must not exceed the bus width.
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    AXI_SIZE_1B   = 3'b000,  //   1 byte  per beat
    AXI_SIZE_2B   = 3'b001,  //   2 bytes per beat
    AXI_SIZE_4B   = 3'b010,  //   4 bytes per beat
    AXI_SIZE_8B   = 3'b011,  //   8 bytes per beat
    AXI_SIZE_16B  = 3'b100,  //  16 bytes per beat
    AXI_SIZE_32B  = 3'b101,  //  32 bytes per beat
    AXI_SIZE_64B  = 3'b110,  //  64 bytes per beat
    AXI_SIZE_128B = 3'b111   // 128 bytes per beat
  } axi4_size_e;

  // ---------------------------------------------------------------------------
  // Cache attribute bits (AWCACHE / ARCACHE)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic allocate;        // [3] Write / Read allocate
    logic other_allocate;  // [2] Other allocate
    logic modifiable;      // [1] Modifiable (cacheable)
    logic bufferable;      // [0] Bufferable
  } axi4_cache_t;

  // ---------------------------------------------------------------------------
  // Protection bits (AWPROT / ARPROT)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic instruction;   // [2] Instruction (1) or data (0) access
    logic non_secure;    // [1] Non-secure (1) or secure (0) access
    logic privileged;    // [0] Privileged (1) or unprivileged (0) access
  } axi4_prot_t;

  // ---------------------------------------------------------------------------
  // axi4_next_addr()
  // Compute the next beat address for a burst transaction.
  //
  //  cur_addr  : byte address of the current beat
  //  axsize    : transfer size code (AWSIZE / ARSIZE)
  //  axburst   : burst type (AWBURST / ARBURST)
  //  axlen     : burst length minus 1 (AWLEN / ARLEN), needed for WRAP mask
  //
  // Returns the byte address of the next beat.
  // ---------------------------------------------------------------------------
  function automatic logic [63:0] axi4_next_addr(
    input logic [63:0] cur_addr,
    input logic [2:0]  axsize,
    input logic [1:0]  axburst,
    input logic [7:0]  axlen
  );
    logic [63:0] increment;
    logic [63:0] wrap_mask;
    logic [63:0] wrap_base;

    increment = 64'(1) << axsize;  // bytes per beat

    case (axburst)
      AXI_BURST_FIXED: return cur_addr;

      AXI_BURST_INCR:  return cur_addr + increment;

      AXI_BURST_WRAP: begin
        // Wrap boundary = (AXLEN+1) * 2^AXSIZE bytes, aligned to that size
        wrap_mask = (64'(axlen + 1) << axsize) - 1;
        wrap_base = cur_addr & ~wrap_mask;
        return wrap_base | ((cur_addr + increment) & wrap_mask);
      end

      default: return cur_addr + increment;
    endcase
  endfunction

  // ---------------------------------------------------------------------------
  // axi4_aligned_addr()
  // Return the aligned version of an address for a given transfer size.
  // Needed when computing burst boundaries (WRAP bursts must start aligned).
  // ---------------------------------------------------------------------------
  function automatic logic [63:0] axi4_aligned_addr(
    input logic [63:0] addr,
    input logic [2:0]  axsize
  );
    logic [63:0] mask;
    mask = ~((64'(1) << axsize) - 1);
    return addr & mask;
  endfunction

endpackage : axi4_pkg
