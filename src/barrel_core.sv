// SPDX-License-Identifier: Apache-2.0
// 4-Thread Barrel-Processed Control Core (60 MHz system, 15 MHz/thread)
//
// Strict round-robin 4-stage pipeline:
//   Stage 0 (Fetch)   : Issue synchronous read to single-port 1024x32 SRAM
//   Stage 1 (Decode)  : Latch fetched instruction, read register file & decode
//   Stage 2 (Execute) : ALU / Branch / Event check / Pin / PHY / FIFO / LSU
//   Stage 3 (Writebk) : Commit Rd, flags, PC, wait state, call stack
//
// Because each thread occupies at most ONE pipeline stage at any instant:
//   - Zero pipeline hazards (no forwarding, no hazard unit, no branch flush)
//   - Strict cycle-exact determinism and non-interference between T0..T3
//   - Single-port 1-cycle SRAM read latency aligns naturally with Fetch->Decode

`default_nettype none

module barrel_core #(
    parameter int NUM_PROTO_PINS = 19
) (
    input  logic        clk,
    input  logic        rst_n,

    // Global control
    input  logic        core_run,
    input  logic [3:0]  thread_en,
    input  logic        host_sram_override,
    input  logic [31:0] ts_cnt,

    // Thread init PC write port (from host regs when thread disabled)
    input  logic [3:0]  init_pc_we,
    input  logic [39:0] init_pc_packed,

    // Host program SRAM arbitration
    input  logic        host_prog_req,
    input  logic        host_prog_we,
    input  logic [9:0]  host_prog_addr,
    input  logic [31:0] host_prog_wdata,
    output logic [31:0] host_prog_rdata,
    output logic        host_prog_rvalid,

    // Host FIFO interface (host pushes to thread RX FIFO, pops from thread TX FIFO)
    //   Wait: clarify direction:
    //   - Host PUSH_TX writes data into thread's TX FIFO (thread pops via FIFO_POP)
    //   - Thread FIFO_PUSH writes data into thread's RX FIFO (host pops via POP_RX)
    input  logic        host_fifo_push_en,
    input  logic        host_fifo_pop_en,
    input  logic [1:0]  host_fifo_tid,
    input  logic [31:0] host_fifo_wdata,
    output logic [31:0] host_fifo_rdata,

    // External Program/Data SRAM interface (1024x32 single-port)
    output logic        sram_en,
    output logic        sram_we,
    output logic        sram_re,
    output logic [9:0]  sram_addr,
    output logic [31:0] sram_bm,
    output logic [31:0] sram_din,
    input  logic [31:0] sram_dout,

    // Protocol pins (synchronized/raw)
    input  logic [NUM_PROTO_PINS-1:0] proto_in,
    output logic [3:0]                thread_pin_out,
    output logic [3:0]                thread_pin_oe,

    // PHY fabric interface
    output logic        phy_cmd_valid,
    output logic [1:0]  phy_cmd_lane,
    output logic [31:0] phy_cmd_word,
    output logic        phy_cfg_we,
    output logic [1:0]  phy_cfg_lane,
    output logic [3:0]  phy_cfg_off,
    output logic [31:0] phy_cfg_wdata,
    output logic        phy_tx_we,
    output logic [1:0]  phy_tx_lane,
    output logic [31:0] phy_tx_wdata,
    input  logic [127:0] phy_rx_packed,
    input  logic [127:0] phy_sts_packed,
    input  logic [31:0]  phy_evt_packed,

    // MitM / Trace interface
    input  logic        mitm_trig_pulse,
    input  logic [31:0] mitm_sts,
    output logic        trace_marker_we,
    output logic [15:0] trace_marker_data,

    // Status & IRQ outputs (packed for tool compatibility)
    output logic [3:0]  thread_halted,
    output logic [3:0]  thread_waiting,
    output logic [3:0]  thread_irq_pulse,
    output logic [31:0] thread_irq_code_packed,
    output logic [39:0] thread_cur_pc_packed,
    output logic [11:0] thread_flags_packed,
    output logic [3:0]  thread_tx_full,
    output logic [3:0]  thread_tx_empty,
    output logic [3:0]  thread_rx_full,
    output logic [3:0]  thread_rx_empty,
    output logic [31:0] thread_evt_pend_packed,
    output logic [15:0] thread_fifo_lvl_packed
);

`include "proto_emu_defs.svh"

  // ---------------------------------------------------------------------------
  // Round-robin slot counter (0 -> 1 -> 2 -> 3 -> 0)
  // ---------------------------------------------------------------------------
  logic [1:0] slot_cnt;

  // Per-thread architectural state (1D arrays for Yosys 0.55 compatibility)
  logic [31:0] regfile     [0:31]; // index = {tid[1:0], reg[2:0]}
  logic [9:0]  pc          [0:3];
  logic        flag_z      [0:3];
  logic        flag_c      [0:3];
  logic        flag_n      [0:3];
  logic        halted      [0:3];
  logic        waiting     [0:3];
  logic [1:0]  wait_kind   [0:3]; // 0=PIN, 1=TS, 2=FIFO, 3=PHY
  logic [31:0] wait_cfg    [0:3];
  logic [1:0]  wait_lane   [0:3];
  logic [7:0]  evt_sticky  [0:15]; // index = {tid[1:0], lane[1:0]}
  logic [9:0]  call_stack  [0:7];  // index = {tid[1:0], sp[0]}
  logic [1:0]  call_sp     [0:3];
  logic [3:0]  pin_out_q;
  logic [3:0]  pin_oe_q;
  logic [7:0]  irq_code_q  [0:3];

  // Per-thread LSU (LDM/STM) pending state (stalls only owning thread!)
  logic        lsu_active  [0:3]; // 1 = next fetch slot performs LDM/STM
  logic        lsu_is_wr   [0:3];
  logic [9:0]  lsu_addr    [0:3];
  logic [31:0] lsu_wdata   [0:3];
  logic [2:0]  lsu_rd      [0:3];
  logic        lsu_wait_rd [0:3]; // 1 = decode slot consumes sram_dout as LDM result

  // Pin edge detection for WAIT_PIN_EDGE (latch edges per thread so 1-cycle pulses aren't missed)
  logic [NUM_PROTO_PINS-1:0] pin_prev;
  wire  [NUM_PROTO_PINS-1:0] pin_rise = proto_in & ~pin_prev;
  wire  [NUM_PROTO_PINS-1:0] pin_fall = ~proto_in & pin_prev;
  logic [NUM_PROTO_PINS-1:0] pin_rise_sticky [0:3];
  logic [NUM_PROTO_PINS-1:0] pin_fall_sticky [0:3];

  // Per-thread TX FIFO (Host -> Thread) and RX FIFO (Thread -> Host)
  logic [31:0] tx_mem   [0:7]; // index = {tid[1:0], ptr[0]}
  logic [1:0]  tx_wptr  [0:3];
  logic [1:0]  tx_rptr  [0:3];
  logic [1:0]  tx_count [0:3];

  logic [31:0] rx_mem   [0:7]; // index = {tid[1:0], ptr[0]}
  logic [1:0]  rx_wptr  [0:3];
  logic [1:0]  rx_rptr  [0:3];
  logic [1:0]  rx_count [0:3];

  // Output assignments
  assign thread_pin_out = pin_out_q;
  assign thread_pin_oe  = pin_oe_q;

  // Unpack vector ports
  wire [9:0]  init_pc_val    [0:3];
  wire [31:0] phy_rx_rdata   [0:3];
  wire [31:0] phy_sts        [0:3];
  wire [7:0]  phy_evt_pulses [0:3];

  localparam logic [1:0] FIFO_DEPTH_2B     = 2'd2;
  localparam logic [4:0] NUM_PROTO_PINS_5B = 5'd19;

  genvar gt;
  generate
    for (gt = 0; gt < 4; gt = gt + 1) begin : g_sts
      localparam logic [1:0] GT_ID = gt;
      assign init_pc_val[gt]                        = init_pc_packed[gt*10 +: 10];
      assign phy_rx_rdata[gt]                       = phy_rx_packed[gt*32 +: 32];
      assign phy_sts[gt]                            = phy_sts_packed[gt*32 +: 32];
      assign phy_evt_pulses[gt]                     = phy_evt_packed[gt*8 +: 8];

      assign thread_halted[gt]                      = halted[gt];
      assign thread_waiting[gt]                     = waiting[gt];
      assign thread_cur_pc_packed[gt*10 +: 10]      = pc[gt];
      assign thread_flags_packed[gt*3 +: 3]         = {flag_n[gt], flag_c[gt], flag_z[gt]};
      assign thread_irq_code_packed[gt*8 +: 8]      = irq_code_q[gt];
      assign thread_tx_full[gt]                     = (tx_count[gt] == FIFO_DEPTH_2B);
      assign thread_tx_empty[gt]                    = (tx_count[gt] == 2'd0);
      assign thread_rx_full[gt]                     = (rx_count[gt] == FIFO_DEPTH_2B);
      assign thread_rx_empty[gt]                    = (rx_count[gt] == 2'd0);
      assign thread_evt_pend_packed[gt*8 +: 8]      = evt_sticky[{GT_ID, wait_lane[gt]}];
      assign thread_fifo_lvl_packed[gt*4 +: 4]      = {rx_count[gt], tx_count[gt]};
    end
  endgenerate

  // Host FIFO read (head of selected thread's RX FIFO)
  always_comb begin
    host_fifo_rdata = 32'h0;
    if (rx_count[host_fifo_tid] != 2'd0) begin
      host_fifo_rdata = rx_mem[{host_fifo_tid, rx_rptr[host_fifo_tid][0]}];
    end
  end

  // ---------------------------------------------------------------------------
  // Pipeline stage registers
  // ---------------------------------------------------------------------------
  // Fetch -> Decode
  logic        fd_valid;
  logic [1:0]  fd_tid;
  logic [9:0]  fd_pc;
  logic        fd_is_lsu_rd;
  logic [2:0]  fd_lsu_rd;
  logic        fd_is_host_rd;
  logic        fd_is_fetch;

  // Decode -> Execute
  logic        de_valid;
  logic [1:0]  de_tid;
  logic [9:0]  de_pc;
  logic [31:0] de_instr;
  logic [31:0] de_rs1_val;
  logic [31:0] de_rs2_val;
  logic        de_flag_z;
  logic        de_flag_c;
  logic        de_flag_n;
  logic        de_is_lsu_rd;
  logic [2:0]  de_lsu_rd;
  logic [31:0] de_lsu_rdata;

  // Execute -> Writeback
  logic        ew_valid;
  logic [1:0]  ew_tid;
  logic        ew_rd_we;
  logic [2:0]  ew_rd_idx;
  logic [31:0] ew_rd_val;
  logic        ew_flags_we;
  logic        ew_flag_z;
  logic        ew_flag_c;
  logic        ew_flag_n;
  logic        ew_pc_we;
  logic [9:0]  ew_next_pc;
  logic        ew_halt_set;
  logic        ew_wait_set;
  logic [1:0]  ew_wait_kind;
  logic [31:0] ew_wait_cfg;
  logic [1:0]  ew_wait_lane;
  logic        ew_call_push;
  logic [9:0]  ew_call_ret_pc;
  logic        ew_call_pop;
  logic        ew_pin_we;
  logic        ew_pin_out_val;
  logic        ew_pin_oe_val;
  logic        ew_irq_set;
  logic [7:0]  ew_irq_code;
  logic        ew_lsu_arm;
  logic        ew_lsu_is_wr;
  logic [9:0]  ew_lsu_addr;
  logic [31:0] ew_lsu_wdata;
  logic [2:0]  ew_lsu_rd;
  logic        ew_evt_clr;
  logic [7:0]  ew_evt_clr_mask;
  logic        ew_pin_edge_clr;
  logic [4:0]  ew_pin_edge_sel;
  logic        ew_pop_tx_fifo;
  logic        ew_push_rx_fifo;
  logic [31:0] ew_push_rx_data;

  // ---------------------------------------------------------------------------
  // Host SRAM request holding queue (1 entry, zero jitter for running threads)
  // ---------------------------------------------------------------------------
  logic        host_req_pend;
  logic        host_req_we_q;
  logic [9:0]  host_req_addr_q;
  logic [31:0] host_req_wdata_q;
  logic        host_rd_pipe;

  // Decide SRAM owner on Stage 0 (Fetch)
  wire cur_can_fetch   = core_run && thread_en[slot_cnt] && !halted[slot_cnt] && !waiting[slot_cnt];
  wire cur_do_lsu      = cur_can_fetch && lsu_active[slot_cnt];
  wire grant_host_sram = host_req_pend && (host_sram_override || !cur_can_fetch);

  always_comb begin
    sram_en   = 1'b0;
    sram_we   = 1'b0;
    sram_re   = 1'b0;
    sram_addr = 10'd0;
    sram_bm   = 32'hFFFF_FFFF;
    sram_din  = 32'h0;

    if (grant_host_sram) begin
      sram_en   = 1'b1;
      sram_we   = host_req_we_q;
      sram_re   = !host_req_we_q;
      sram_addr = host_req_addr_q;
      sram_din  = host_req_wdata_q;
    end else if (cur_do_lsu) begin
      sram_en   = 1'b1;
      sram_we   = lsu_is_wr[slot_cnt];
      sram_re   = !lsu_is_wr[slot_cnt];
      sram_addr = lsu_addr[slot_cnt];
      sram_din  = lsu_wdata[slot_cnt];
    end else if (cur_can_fetch) begin
      sram_en   = 1'b1;
      sram_we   = 1'b0;
      sram_re   = 1'b1;
      sram_addr = pc[slot_cnt];
    end
  end

  // Helper: read register file (R0 = 0)
  function logic [31:0] rf_read(input logic [1:0] tid, input logic [2:0] idx);
    if (idx == 3'd0) rf_read = 32'h0;
    else             rf_read = regfile[{tid, idx}];
  endfunction

  // Helper: bit-reverse 32-bit word
  function logic [31:0] bitrev32(input logic [31:0] v);
    integer k;
    for (k = 0; k < 32; k = k + 1) begin
      bitrev32[k] = v[31 - k];
    end
  endfunction

  // Helper: popcount 32-bit word
  function logic [31:0] popcnt32(input logic [31:0] v);
    integer k;
    logic [5:0] acc;
    acc = 6'd0;
    for (k = 0; k < 32; k = k + 1) begin
      acc = acc + {5'd0, v[k]};
    end
    popcnt32 = {26'd0, acc};
  endfunction

  // Helper: ALU computation
  function logic [32:0] alu_exec(
      input logic [3:0]  op,
      input logic [31:0] a,
      input logic [31:0] b
  );
    logic [32:0] res;
    logic [4:0]  sh;
    sh  = b[4:0];
    res = 33'd0;
    case (op)
      ALU_ADD:    res = {1'b0, a} + {1'b0, b};
      ALU_SUB:    res = {1'b0, a} - {1'b0, b};
      ALU_AND:    res = {1'b0, a & b};
      ALU_OR:     res = {1'b0, a | b};
      ALU_XOR:    res = {1'b0, a ^ b};
      ALU_SHL:    res = {1'b0, a << sh};
      ALU_SHR:    res = {1'b0, a >> sh};
      ALU_SAR:    res = {1'b0, $signed(a) >>> sh};
      ALU_ROL:    res = (sh == 5'd0) ? {1'b0, a} : {1'b0, (a << sh) | (a >> (6'd32 - {1'b0, sh}))};
      ALU_ROR:    res = (sh == 5'd0) ? {1'b0, a} : {1'b0, (a >> sh) | (a << (6'd32 - {1'b0, sh}))};
      ALU_BITREV: res = {1'b0, bitrev32(a)};
      ALU_PARITY: res = {32'd0, ^a};
      ALU_CMP:    res = {1'b0, a} - {1'b0, b};
      ALU_NOT:    res = {1'b0, ~a};
      ALU_MOV:    res = {1'b0, a};
      ALU_POPCNT: res = {1'b0, popcnt32(a)};
      default:    res = 33'd0;
    endcase
    alu_exec = res;
  endfunction

  // Helper: check if thread waiting condition is satisfied
  function logic wait_satisfied(
      input logic [1:0]  tid,
      input logic [1:0]  wkind,
      input logic [31:0] wcfg,
      input logic [1:0]  wlane
  );
    logic [4:0]  psel;
    logic [1:0]  pmode;
    logic        plevel;
    logic [31:0] delta;
    logic [7:0]  ev_mask;
    logic        fifo_cond;
    wait_satisfied = 1'b0;
    case (wkind)
      2'd0: begin // WAIT_PIN_EDGE / LEVEL
        psel   = wcfg[4:0];
        pmode  = wcfg[6:5];
        plevel = wcfg[7];
        if (psel < NUM_PROTO_PINS_5B) begin
          case (pmode)
            EDGE_LEVEL: wait_satisfied = (proto_in[psel] == plevel);
            EDGE_RISE:  wait_satisfied = pin_rise_sticky[tid][psel];
            EDGE_FALL:  wait_satisfied = pin_fall_sticky[tid][psel];
            EDGE_BOTH:  wait_satisfied = pin_rise_sticky[tid][psel] || pin_fall_sticky[tid][psel];
          endcase
        end
      end
      2'd1: begin // WAIT_TIMESTAMP (wrap-safe signed comparison: ts_cnt >= target)
        delta = ts_cnt - wcfg;
        wait_satisfied = !delta[31];
      end
      2'd2: begin // WAIT_FIFO: wcfg[0]=0 wait TX not empty (thread pop), 1=wait RX not full (thread push)
                  //            wcfg[1]=1 inverts to host perspective (TX not full / RX not empty)
        if (wcfg[0] == 1'b0) begin
          fifo_cond = (tx_count[tid] != 2'd0); // data ready for thread to pop
        end else begin
          fifo_cond = (rx_count[tid] != FIFO_DEPTH_2B); // space available for thread to push
        end
        wait_satisfied = wcfg[1] ? !fifo_cond : fifo_cond;
      end
      2'd3: begin // WAIT_PHY_EVENT: wcfg[7:0] = event mask, wcfg[8] = OR(0)/AND(1)
        ev_mask = wcfg[7:0];
        if (wcfg[8]) begin
          wait_satisfied = ((evt_sticky[{tid, wlane}] & ev_mask) == ev_mask) && (ev_mask != 8'h00);
        end else begin
          wait_satisfied = ((evt_sticky[{tid, wlane}] & ev_mask) != 8'h00);
        end
        // Note: also allow live CRC_ZERO status bit check
        if (ev_mask[EVT_CRC_ZERO] && phy_sts[wlane][5]) begin
          wait_satisfied = 1'b1;
        end
      end
    endcase
  endfunction

  // ---------------------------------------------------------------------------
  // Decode-stage instruction fields (for Execute stage)
  // ---------------------------------------------------------------------------
  wire [3:0]  ex_op    = de_instr[31:28];
  wire [3:0]  ex_sub   = de_instr[27:24];
  wire [2:0]  ex_rd    = de_instr[23:21];
  wire [2:0]  ex_rs1   = de_instr[20:18];
  wire [2:0]  ex_rs2   = de_instr[17:15];
  wire [15:0] ex_imm16 = de_instr[15:0];
  wire [31:0] ex_sext16 = {{16{ex_imm16[15]}}, ex_imm16};
  wire [31:0] ex_zext16 = {16'h0, ex_imm16};
  wire [9:0]  ex_tgt10 = de_instr[9:0];
  wire [4:0]  ex_pin   = de_instr[4:0];

  // Combinational decode of Execute-stage side-effect requests
  logic        ex_phy_cmd_v;
  logic [1:0]  ex_phy_cmd_l;
  logic [31:0] ex_phy_cmd_w;
  logic        ex_phy_cfg_w;
  logic [1:0]  ex_phy_cfg_l;
  logic [3:0]  ex_phy_cfg_o;
  logic [31:0] ex_phy_cfg_d;
  logic        ex_phy_tx_w;
  logic [1:0]  ex_phy_tx_l;
  logic [31:0] ex_phy_tx_d;
  logic        ex_trace_we;
  logic [15:0] ex_trace_data;

  // Next-cycle combinational outputs from Execute stage
  always_comb begin
    phy_cmd_valid     = ex_phy_cmd_v;
    phy_cmd_lane      = ex_phy_cmd_l;
    phy_cmd_word      = ex_phy_cmd_w;
    phy_cfg_we        = ex_phy_cfg_w;
    phy_cfg_lane      = ex_phy_cfg_l;
    phy_cfg_off       = ex_phy_cfg_o;
    phy_cfg_wdata     = ex_phy_cfg_d;
    phy_tx_we         = ex_phy_tx_w;
    phy_tx_lane       = ex_phy_tx_l;
    phy_tx_wdata      = ex_phy_tx_d;
    trace_marker_we   = ex_trace_we;
    trace_marker_data = ex_trace_data;
  end

  // Temporary vars for Execute stage
  logic [32:0] alu_res;
  logic        br_taken;
  logic [31:0] imm_eff;
  logic        tx_push;
  logic        tx_pop;
  logic        rx_push;
  logic        rx_pop;

  // Wait-stage wake check on Decode/Execute slot is simpler inside the sequential pipeline:
  // A waiting thread checks wait_satisfied() on its Fetch slot; if satisfied, clears waiting
  // and resumes fetching PC on its next slot!
  // (No wasted cycles polling; 100% deterministic.)

  // ---------------------------------------------------------------------------
  // Main synchronous pipeline & state update
  // ---------------------------------------------------------------------------
  integer i, j;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      slot_cnt         <= 2'd0;
      pin_prev         <= '0;
      pin_out_q        <= 4'b0;
      pin_oe_q         <= 4'b0;
      thread_irq_pulse <= 4'b0;

      host_req_pend    <= 1'b0;
      host_req_we_q    <= 1'b0;
      host_req_addr_q  <= 10'd0;
      host_req_wdata_q <= 32'd0;
      host_rd_pipe     <= 1'b0;
      host_prog_rdata  <= 32'd0;
      host_prog_rvalid <= 1'b0;

      fd_valid         <= 1'b0;
      fd_tid           <= 2'd0;
      fd_pc            <= 10'd0;
      fd_is_lsu_rd     <= 1'b0;
      fd_lsu_rd        <= 3'd0;
      fd_is_host_rd    <= 1'b0;
      fd_is_fetch      <= 1'b0;

      de_valid         <= 1'b0;
      de_tid           <= 2'd0;
      de_pc            <= 10'd0;
      de_instr         <= 32'd0;
      de_rs1_val       <= 32'd0;
      de_rs2_val       <= 32'd0;
      de_flag_z        <= 1'b0;
      de_flag_c        <= 1'b0;
      de_flag_n        <= 1'b0;
      de_is_lsu_rd     <= 1'b0;
      de_lsu_rd        <= 3'd0;
      de_lsu_rdata     <= 32'd0;

      ew_valid         <= 1'b0;
      ew_tid           <= 2'd0;
      ew_rd_we         <= 1'b0;
      ew_rd_idx        <= 3'd0;
      ew_rd_val        <= 32'd0;
      ew_flags_we      <= 1'b0;
      ew_flag_z        <= 1'b0;
      ew_flag_c        <= 1'b0;
      ew_flag_n        <= 1'b0;
      ew_pc_we         <= 1'b0;
      ew_next_pc       <= 10'd0;
      ew_halt_set      <= 1'b0;
      ew_wait_set      <= 1'b0;
      ew_wait_kind     <= 2'd0;
      ew_wait_cfg      <= 32'd0;
      ew_wait_lane     <= 2'd0;
      ew_call_push     <= 1'b0;
      ew_call_ret_pc   <= 10'd0;
      ew_call_pop      <= 1'b0;
      ew_pin_we        <= 1'b0;
      ew_pin_out_val   <= 1'b0;
      ew_pin_oe_val    <= 1'b0;
      ew_irq_set       <= 1'b0;
      ew_irq_code      <= 8'd0;
      ew_lsu_arm       <= 1'b0;
      ew_lsu_is_wr     <= 1'b0;
      ew_lsu_addr      <= 10'd0;
      ew_lsu_wdata     <= 32'd0;
      ew_lsu_rd        <= 3'd0;
      ew_evt_clr       <= 1'b0;
      ew_evt_clr_mask  <= 8'd0;
      ew_pin_edge_clr  <= 1'b0;
      ew_pin_edge_sel  <= 5'd0;
      ew_pop_tx_fifo   <= 1'b0;
      ew_push_rx_fifo  <= 1'b0;
      ew_push_rx_data  <= 32'd0;

      ex_phy_cmd_v     <= 1'b0;
      ex_phy_cmd_l     <= 2'd0;
      ex_phy_cmd_w     <= 32'd0;
      ex_phy_cfg_w     <= 1'b0;
      ex_phy_cfg_l     <= 2'd0;
      ex_phy_cfg_o     <= 4'd0;
      ex_phy_cfg_d     <= 32'd0;
      ex_phy_tx_w      <= 1'b0;
      ex_phy_tx_l      <= 2'd0;
      ex_phy_tx_d      <= 32'd0;
      ex_trace_we      <= 1'b0;
      ex_trace_data    <= 16'd0;

      for (i = 0; i < 4; i = i + 1) begin
        pc[i]              <= 10'd0;
        flag_z[i]          <= 1'b0;
        flag_c[i]          <= 1'b0;
        flag_n[i]          <= 1'b0;
        halted[i]          <= 1'b0;
        waiting[i]         <= 1'b0;
        wait_kind[i]       <= 2'd0;
        wait_cfg[i]        <= 32'd0;
        wait_lane[i]       <= 2'd0;
        for (j = 0; j < 4; j = j + 1) begin
          evt_sticky[{i[1:0], j[1:0]}] <= 8'd0;
        end
        call_sp[i]         <= 2'd0;
        irq_code_q[i]      <= 8'd0;
        lsu_active[i]      <= 1'b0;
        lsu_is_wr[i]       <= 1'b0;
        lsu_addr[i]        <= 10'd0;
        lsu_wdata[i]       <= 32'd0;
        lsu_rd[i]          <= 3'd0;
        lsu_wait_rd[i]     <= 1'b0;
        pin_rise_sticky[i] <= '0;
        pin_fall_sticky[i] <= '0;
        tx_wptr[i]         <= 2'd0;
        tx_rptr[i]         <= 2'd0;
        tx_count[i]        <= 2'd0;
        rx_wptr[i]         <= 2'd0;
        rx_rptr[i]         <= 2'd0;
        rx_count[i]        <= 2'd0;
        for (j = 0; j < 8; j = j + 1) begin
          regfile[{i[1:0], j[2:0]}] <= 32'd0;
        end
        for (j = 0; j < CALL_DEPTH; j = j + 1) begin
          call_stack[{i[1:0], j[0]}] <= 10'd0;
        end
        for (j = 0; j < FIFO_DEPTH; j = j + 1) begin
          tx_mem[{i[1:0], j[0]}] <= 32'd0;
          rx_mem[{i[1:0], j[0]}] <= 32'd0;
        end
      end
    end else begin
      // Single-cycle pulse defaults
      thread_irq_pulse <= 4'b0;
      host_prog_rvalid <= 1'b0;
      ex_phy_cmd_v     <= 1'b0;
      ex_phy_cfg_w     <= 1'b0;
      ex_phy_tx_w      <= 1'b0;
      ex_trace_we      <= 1'b0;

      // Latch pin edges and PHY/MitM events across all threads every cycle
      pin_prev <= proto_in;
      for (i = 0; i < 4; i = i + 1) begin
        pin_rise_sticky[i] <= pin_rise_sticky[i] | pin_rise;
        pin_fall_sticky[i] <= pin_fall_sticky[i] | pin_fall;
        for (j = 0; j < 4; j = j + 1) begin
          evt_sticky[{i[1:0], j[1:0]}] <= evt_sticky[{i[1:0], j[1:0]}] | phy_evt_pulses[j] | {mitm_trig_pulse, 7'b0};
        end
      end

      // Capture host SRAM requests
      if (host_prog_req) begin
        host_req_pend    <= 1'b1;
        host_req_we_q    <= host_prog_we;
        host_req_addr_q  <= host_prog_addr;
        host_req_wdata_q <= host_prog_wdata;
      end

      // Complete host SRAM read from previous Fetch cycle
      host_rd_pipe <= 1'b0;
      if (host_rd_pipe) begin
        host_prog_rdata  <= sram_dout;
        host_prog_rvalid <= 1'b1;
      end

      // Host writes to initial PC / re-enable clears halted/waiting
      for (i = 0; i < 4; i = i + 1) begin
        if (init_pc_we[i] && !thread_en[i]) begin
          pc[i]              <= init_pc_val[i];
          halted[i]          <= 1'b0;
          waiting[i]         <= 1'b0;
          lsu_active[i]      <= 1'b0;
          lsu_wait_rd[i]     <= 1'b0;
          call_sp[i]         <= 2'd0;
          for (j = 0; j < 4; j = j + 1) begin
            evt_sticky[{i[1:0], j[1:0]}] <= 8'd0;
          end
          pin_rise_sticky[i] <= '0;
          pin_fall_sticky[i] <= '0;
        end
      end

      // Advance round-robin slot
      slot_cnt <= slot_cnt + 2'd1;

      // -----------------------------------------------------------------------
      // Stage 0: FETCH (synchronous SRAM read initiated combinatorially above)
      // -----------------------------------------------------------------------
      fd_valid      <= 1'b0;
      fd_is_lsu_rd  <= 1'b0;
      fd_is_host_rd <= 1'b0;
      fd_is_fetch   <= 1'b0;

      // Check if sleeping thread wakes up on its own slot
      if (core_run && thread_en[slot_cnt] && !halted[slot_cnt] && waiting[slot_cnt]) begin
        if (wait_satisfied(slot_cnt, wait_kind[slot_cnt], wait_cfg[slot_cnt], wait_lane[slot_cnt])) begin
          waiting[slot_cnt] <= 1'b0;
          if (wait_kind[slot_cnt] == 2'd0) begin
            // Clear consumed pin edge sticky bits for this thread
            pin_rise_sticky[slot_cnt][wait_cfg[slot_cnt][4:0]] <= 1'b0;
            pin_fall_sticky[slot_cnt][wait_cfg[slot_cnt][4:0]] <= 1'b0;
          end else if (wait_kind[slot_cnt] == 2'd3) begin
            // Clear consumed PHY/MitM sticky bits on the waited lane
            evt_sticky[{slot_cnt, wait_lane[slot_cnt]}] <=
                evt_sticky[{slot_cnt, wait_lane[slot_cnt]}] & ~wait_cfg[slot_cnt][7:0];
          end
        end
      end

      if (grant_host_sram) begin
        host_req_pend <= 1'b0;
        if (!host_req_we_q) begin
          host_rd_pipe  <= 1'b1;
          fd_is_host_rd <= 1'b1;
        end
      end else if (cur_do_lsu) begin
        lsu_active[slot_cnt] <= 1'b0;
        if (!lsu_is_wr[slot_cnt]) begin
          fd_valid     <= 1'b1;
          fd_tid       <= slot_cnt;
          fd_pc        <= pc[slot_cnt];
          fd_is_lsu_rd <= 1'b1;
          fd_lsu_rd    <= lsu_rd[slot_cnt];
        end
      end else if (cur_can_fetch) begin
        fd_valid    <= 1'b1;
        fd_tid      <= slot_cnt;
        fd_pc       <= pc[slot_cnt];
        fd_is_fetch <= 1'b1;
      end

      // -----------------------------------------------------------------------
      // Stage 1: DECODE (sram_dout now holds fetched instruction or LDM data)
      // -----------------------------------------------------------------------
      de_valid     <= 1'b0;
      de_is_lsu_rd <= 1'b0;

      if (fd_valid) begin
        de_valid <= 1'b1;
        de_tid   <= fd_tid;
        de_pc    <= fd_pc;
        if (fd_is_lsu_rd) begin
          de_is_lsu_rd <= 1'b1;
          de_lsu_rd    <= fd_lsu_rd;
          de_lsu_rdata <= sram_dout;
          de_instr     <= 32'h0;
        end else begin
          de_instr   <= sram_dout;
          de_rs1_val <= rf_read(fd_tid, sram_dout[20:18]);
          de_rs2_val <= rf_read(fd_tid, sram_dout[17:15]);
          de_flag_z  <= flag_z[fd_tid];
          de_flag_c  <= flag_c[fd_tid];
          de_flag_n  <= flag_n[fd_tid];
        end
      end

      // -----------------------------------------------------------------------
      // Stage 2: EXECUTE
      // -----------------------------------------------------------------------
      ew_valid        <= 1'b0;
      ew_rd_we        <= 1'b0;
      ew_flags_we     <= 1'b0;
      ew_pc_we        <= 1'b0;
      ew_halt_set     <= 1'b0;
      ew_wait_set     <= 1'b0;
      ew_call_push    <= 1'b0;
      ew_call_pop     <= 1'b0;
      ew_pin_we       <= 1'b0;
      ew_irq_set      <= 1'b0;
      ew_lsu_arm      <= 1'b0;
      ew_evt_clr      <= 1'b0;
      ew_pin_edge_clr <= 1'b0;
      ew_pop_tx_fifo  <= 1'b0;
      ew_push_rx_fifo <= 1'b0;

      if (de_valid) begin
        ew_valid   <= 1'b1;
        ew_tid     <= de_tid;
        ew_next_pc <= de_pc + 10'd1;
        ew_pc_we   <= 1'b1;

        if (de_is_lsu_rd) begin
          // Complete LDM writeback without advancing PC again
          ew_pc_we  <= 1'b0;
          ew_rd_we  <= (de_lsu_rd != 3'd0);
          ew_rd_idx <= de_lsu_rd;
          ew_rd_val <= de_lsu_rdata;
        end else begin
          case (ex_op)
            OP_SYS: begin
              case (ex_sub)
                SYS_NOP: ;
                SYS_HALT: begin
                  ew_halt_set <= 1'b1;
                  ew_pc_we    <= 1'b0;
                end
                SYS_IRQ: begin
                  ew_irq_set  <= 1'b1;
                  ew_irq_code <= ex_imm16[7:0];
                end
                SYS_PIN_SET: begin
                  // imm16[0] = out val, imm16[1] = oe val, imm16[2] = use Rs1[1:0] instead
                  ew_pin_we      <= 1'b1;
                  ew_pin_out_val <= ex_imm16[2] ? de_rs1_val[0] : ex_imm16[0];
                  ew_pin_oe_val  <= ex_imm16[2] ? de_rs1_val[1] : ex_imm16[1];
                end
                SYS_PIN_GET: begin
                  ew_rd_we  <= (ex_rd != 3'd0);
                  ew_rd_idx <= ex_rd;
                  ew_rd_val <= (ex_pin < NUM_PROTO_PINS_5B) ? {31'd0, proto_in[ex_pin]} : 32'd0;
                end
                SYS_TS_RD: begin
                  ew_rd_we  <= (ex_rd != 3'd0);
                  ew_rd_idx <= ex_rd;
                  ew_rd_val <= ts_cnt;
                end
                SYS_TID: begin
                  ew_rd_we  <= (ex_rd != 3'd0);
                  ew_rd_idx <= ex_rd;
                  ew_rd_val <= {30'd0, de_tid};
                end
                SYS_PHY_STS: begin
                  ew_rd_we  <= (ex_rd != 3'd0);
                  ew_rd_idx <= ex_rd;
                  ew_rd_val <= phy_sts[ex_imm16[1:0]];
                end
                SYS_MITM_STS: begin
                  ew_rd_we  <= (ex_rd != 3'd0);
                  ew_rd_idx <= ex_rd;
                  ew_rd_val <= mitm_sts;
                end
                SYS_CLR_EVT: begin
                  ew_evt_clr      <= 1'b1;
                  ew_evt_clr_mask <= ex_imm16[7:0];
                end
                default: ;
              endcase
            end

            OP_ALU_RR: begin
              alu_res     = alu_exec(ex_sub, de_rs1_val, de_rs2_val);
              ew_flags_we <= 1'b1;
              ew_flag_z   <= (alu_res[31:0] == 32'd0);
              ew_flag_c   <= alu_res[32];
              ew_flag_n   <= alu_res[31];
              if (ex_sub != ALU_CMP) begin
                ew_rd_we  <= (ex_rd != 3'd0);
                ew_rd_idx <= ex_rd;
                ew_rd_val <= alu_res[31:0];
              end
            end

            OP_ALU_RI: begin
              // Zero-extend for bitwise logic ops, sign-extend for arithmetic/CMP
              imm_eff     = (ex_sub == ALU_AND || ex_sub == ALU_OR || ex_sub == ALU_XOR)
                            ? ex_zext16 : ex_sext16;
              alu_res     = alu_exec(ex_sub, de_rs1_val, imm_eff);
              ew_flags_we <= 1'b1;
              ew_flag_z   <= (alu_res[31:0] == 32'd0);
              ew_flag_c   <= alu_res[32];
              ew_flag_n   <= alu_res[31];
              if (ex_sub != ALU_CMP) begin
                ew_rd_we  <= (ex_rd != 3'd0);
                ew_rd_idx <= ex_rd;
                ew_rd_val <= alu_res[31:0];
              end
            end

            OP_LUI: begin
              ew_rd_we  <= (ex_rd != 3'd0);
              ew_rd_idx <= ex_rd;
              ew_rd_val <= {ex_imm16, 16'h0000};
            end

            OP_LDM: begin
              ew_lsu_arm   <= 1'b1;
              ew_lsu_is_wr <= 1'b0;
              ew_lsu_addr  <= de_rs1_val[9:0] + ex_tgt10;
              ew_lsu_rd    <= ex_rd;
            end

            OP_STM: begin
              ew_lsu_arm   <= 1'b1;
              ew_lsu_is_wr <= 1'b1;
              ew_lsu_addr  <= de_rs1_val[9:0] + ex_tgt10;
              ew_lsu_wdata <= de_rs2_val;
            end

            OP_BRANCH: begin
              br_taken = 1'b0;
              case (ex_sub)
                BR_ALW:    br_taken = 1'b1;
                BR_Z:      br_taken = de_flag_z;
                BR_NZ:     br_taken = !de_flag_z;
                BR_C:      br_taken = de_flag_c;
                BR_NC:     br_taken = !de_flag_c;
                BR_N:      br_taken = de_flag_n;
                BR_NN:     br_taken = !de_flag_n;
                BR_PIN_HI: br_taken = (de_instr[14:10] < NUM_PROTO_PINS_5B) ? proto_in[de_instr[14:10]] : 1'b0;
                BR_PIN_LO: br_taken = (de_instr[14:10] < NUM_PROTO_PINS_5B) ? !proto_in[de_instr[14:10]] : 1'b1;
                BR_CALL: begin
                  br_taken       = 1'b1;
                  ew_call_push   <= 1'b1;
                  ew_call_ret_pc <= de_pc + 10'd1;
                end
                BR_RET: begin
                  br_taken    = 1'b1;
                  ew_call_pop <= 1'b1;
                  ew_next_pc  <= call_stack[{de_tid, ~call_sp[de_tid][0]}];
                end
                default: br_taken = 1'b0;
              endcase
              if (br_taken && ex_sub != BR_RET) begin
                ew_next_pc <= ex_tgt10;
              end
            end

            OP_WAIT_PIN: begin
              // [4:0]=pin_sel, [6:5]=mode(level/rise/fall/both), [7]=level_val
              ew_wait_set  <= 1'b1;
              ew_wait_kind <= 2'd0;
              ew_wait_cfg  <= {24'd0, ex_imm16[7:0]};
            end

            OP_WAIT_TS: begin
              // sub[0]=0: wait until ts_cnt == Rs1; sub[0]=1: wait until ts_cnt + imm16 (relative delay)
              ew_wait_set  <= 1'b1;
              ew_wait_kind <= 2'd1;
              ew_wait_cfg  <= ex_sub[0] ? (ts_cnt + ex_zext16) : de_rs1_val;
            end

            OP_WAIT_FIFO: begin
              // imm16[0]: 0=TX not empty (thread pop), 1=RX not full (thread push)
              ew_wait_set  <= 1'b1;
              ew_wait_kind <= 2'd2;
              ew_wait_cfg  <= {30'd0, ex_imm16[1:0]};
            end

            OP_WAIT_PHY: begin
              // [25:24]=lane, [7:0]=event mask, [8]=AND mode
              ew_wait_set  <= 1'b1;
              ew_wait_kind <= 2'd3;
              ew_wait_lane <= ex_sub[1:0];
              ew_wait_cfg  <= {23'd0, ex_imm16[8:0]};
            end

            OP_PHY_CMD: begin
              // [25:24]=lane, [26]=use Rs1 as cmd word (else zext16(imm16))
              ex_phy_cmd_v <= 1'b1;
              ex_phy_cmd_l <= ex_sub[1:0];
              ex_phy_cmd_w <= ex_sub[2] ? de_rs1_val : {16'd0, ex_imm16};
            end

            OP_PHY_CFG: begin
              // [25:24]=lane, [3:0]=cfg reg offset, Rs1=data
              ex_phy_cfg_w <= 1'b1;
              ex_phy_cfg_l <= ex_sub[1:0];
              ex_phy_cfg_o <= ex_imm16[3:0];
              ex_phy_cfg_d <= de_rs1_val;
            end

            OP_FIFO_PUSH: begin
              // sub[0]=0: push Rs1 to thread RX FIFO (to Host);
              // sub[0]=1: write Rs1 directly to PHY lane TX data (lane = sub[2:1])
              if (ex_sub[0]) begin
                ex_phy_tx_w <= 1'b1;
                ex_phy_tx_l <= ex_sub[2:1];
                ex_phy_tx_d <= de_rs1_val;
              end else begin
                ew_push_rx_fifo <= 1'b1;
                ew_push_rx_data <= de_rs1_val;
              end
            end

            OP_FIFO_POP: begin
              // sub[0]=0: pop thread TX FIFO (from Host) into Rd;
              // sub[0]=1: read PHY lane RX data (lane = sub[2:1]) into Rd
              ew_rd_we  <= (ex_rd != 3'd0);
              ew_rd_idx <= ex_rd;
              if (ex_sub[0]) begin
                ew_rd_val <= phy_rx_rdata[ex_sub[2:1]];
              end else begin
                ew_rd_val      <= (tx_count[de_tid] != 2'd0)
                                  ? tx_mem[{de_tid, tx_rptr[de_tid][0]}] : 32'd0;
                ew_pop_tx_fifo <= 1'b1;
              end
            end

            OP_TRACE: begin
              // Write manual 16-bit marker to RLE Trace engine
              ex_trace_we   <= 1'b1;
              ex_trace_data <= ex_sub[0] ? de_rs1_val[15:0] : ex_imm16;
            end

            default: ;
          endcase
        end
      end

      // -----------------------------------------------------------------------
      // Stage 3: WRITEBACK
      // -----------------------------------------------------------------------
      if (ew_valid) begin
        if (ew_rd_we && ew_rd_idx != 3'd0) begin
          regfile[{ew_tid, ew_rd_idx}] <= ew_rd_val;
        end
        if (ew_flags_we) begin
          flag_z[ew_tid] <= ew_flag_z;
          flag_c[ew_tid] <= ew_flag_c;
          flag_n[ew_tid] <= ew_flag_n;
        end
        if (ew_pc_we) begin
          pc[ew_tid] <= ew_next_pc;
        end
        if (ew_halt_set) begin
          halted[ew_tid] <= 1'b1;
        end
        if (ew_wait_set) begin
          waiting[ew_tid]   <= 1'b1;
          wait_kind[ew_tid] <= ew_wait_kind;
          wait_cfg[ew_tid]  <= ew_wait_cfg;
          wait_lane[ew_tid] <= ew_wait_lane;
        end
        if (ew_call_push) begin
          call_stack[{ew_tid, call_sp[ew_tid][0]}] <= ew_call_ret_pc;
          call_sp[ew_tid] <= call_sp[ew_tid] + 2'd1;
        end else if (ew_call_pop) begin
          call_sp[ew_tid] <= call_sp[ew_tid] - 2'd1;
        end
        if (ew_pin_we) begin
          pin_out_q[ew_tid] <= ew_pin_out_val;
          pin_oe_q[ew_tid]  <= ew_pin_oe_val;
        end
        if (ew_irq_set) begin
          thread_irq_pulse[ew_tid] <= 1'b1;
          irq_code_q[ew_tid]       <= ew_irq_code;
        end
        if (ew_lsu_arm) begin
          lsu_active[ew_tid] <= 1'b1;
          lsu_is_wr[ew_tid]  <= ew_lsu_is_wr;
          lsu_addr[ew_tid]   <= ew_lsu_addr;
          lsu_wdata[ew_tid]  <= ew_lsu_wdata;
          lsu_rd[ew_tid]     <= ew_lsu_rd;
        end
        if (ew_evt_clr) begin
          for (j = 0; j < 4; j = j + 1) begin
            evt_sticky[{ew_tid, j[1:0]}] <= evt_sticky[{ew_tid, j[1:0]}] & ~ew_evt_clr_mask;
          end
        end
      end

      // -----------------------------------------------------------------------
      // FIFO updates (handle simultaneous host and thread access safely!)
      // -----------------------------------------------------------------------
      for (i = 0; i < 4; i = i + 1) begin
        // TX FIFO (Host pushes, Thread pops)
        tx_push = host_fifo_push_en && (host_fifo_tid == i[1:0]) && (tx_count[i] < FIFO_DEPTH_2B);
        tx_pop  = ew_valid && ew_pop_tx_fifo && (ew_tid == i[1:0]) && (tx_count[i] > 2'd0);
        if (tx_push) begin
          tx_mem[{i[1:0], tx_wptr[i][0]}] <= host_fifo_wdata;
          tx_wptr[i] <= tx_wptr[i] + 2'd1;
        end
        if (tx_pop) begin
          tx_rptr[i] <= tx_rptr[i] + 2'd1;
        end
        case ({tx_push, tx_pop})
          2'b10: tx_count[i] <= tx_count[i] + 2'd1;
          2'b01: tx_count[i] <= tx_count[i] - 2'd1;
          default: ;
        endcase

        // RX FIFO (Thread pushes, Host pops)
        rx_push = ew_valid && ew_push_rx_fifo && (ew_tid == i[1:0]) && (rx_count[i] < FIFO_DEPTH_2B);
        rx_pop  = host_fifo_pop_en && (host_fifo_tid == i[1:0]) && (rx_count[i] > 2'd0);
        if (rx_push) begin
          rx_mem[{i[1:0], rx_wptr[i][0]}] <= ew_push_rx_data;
          rx_wptr[i] <= rx_wptr[i] + 2'd1;
        end
        if (rx_pop) begin
          rx_rptr[i] <= rx_rptr[i] + 2'd1;
        end
        case ({rx_push, rx_pop})
          2'b10: rx_count[i] <= rx_count[i] + 2'd1;
          2'b01: rx_count[i] <= rx_count[i] - 2'd1;
          default: ;
        endcase
      end
    end
  end

endmodule

`default_nettype wire
