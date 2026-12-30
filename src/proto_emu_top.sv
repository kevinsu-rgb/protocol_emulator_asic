// SPDX-License-Identifier: Apache-2.0
// Protocol Emulator ASIC Top-Level Integration
//
// Combines:
//   - RP2350 Host SPI Slave Controller (bootload, regs, FIFOs, SRAM access)
//   - 4-Thread Barrel-Processed Core + RM_IHPSG13_1P_1024x32 SRAM
//   - 60 MHz 4-Lane Programmable PHY Fabric (CRC, coder, stuffer, DPLL, collision)
//   - Inline MitM Pattern Trigger & Fault-Injection Engine
//   - RLE Trace / Replay Engine + RM_IHPSG13_1P_1024x16 SRAM
//   - 19-Pin Protocol I/O Crossbar
//
// Tiny Tapeout Pin Allocation:
//   ui_in[0]   : HOST_SCLK
//   ui_in[1]   : HOST_CS_N
//   ui_in[2]   : HOST_MOSI
//   uo_out[0]  : HOST_MISO
//   uo_out[1]  : HOST_IRQ
//   ui_in[7:3] : Protocol inputs  (crossbar indices 8..12)
//   uo_out[7:2]: Protocol outputs (crossbar indices 13..18)
//   uio[7:0]   : Protocol bidir   (crossbar indices 0..7, full OE control)

`default_nettype none

module proto_emu_top (
    input  logic       clk,
    input  logic       rst_n,
    input  logic [7:0] ui_in,
    output logic [7:0] uo_out,
    input  logic [7:0] uio_in,
    output logic [7:0] uio_out,
    output logic [7:0] uio_oe
);

  localparam int NUM_PROTO_PINS = 19;
`include "proto_emu_defs.svh"

  // ---------------------------------------------------------------------------
  // Host SPI Controller Signals
  // ---------------------------------------------------------------------------
  logic        spi_miso;
  logic        host_prog_req;
  logic        host_prog_we;
  logic [9:0]  host_prog_addr;
  logic [31:0] host_prog_wdata;
  logic [31:0] host_prog_rdata;
  logic        host_prog_rvalid;

  logic        host_trace_req;
  logic        host_trace_we;
  logic [9:0]  host_trace_addr;
  logic [15:0] host_trace_wdata;
  logic [15:0] host_trace_rdata;
  logic        host_trace_rvalid;

  logic        reg_we;
  logic        reg_re;
  logic [9:0]  reg_addr;
  logic [31:0] reg_wdata;
  logic [31:0] reg_rdata;

  logic        host_fifo_push_en;
  logic        host_fifo_pop_en;
  logic [1:0]  host_fifo_tid;
  logic [31:0] host_fifo_wdata;
  logic [31:0] host_fifo_rdata;

  logic        spi_soft_rst;

  host_spi_ctrl u_host_spi (
      .clk           (clk),
      .rst_n         (rst_n),
      .spi_sclk      (ui_in[0]),
      .spi_cs_n      (ui_in[1]),
      .spi_mosi      (ui_in[2]),
      .spi_miso      (spi_miso),
      .prog_req      (host_prog_req),
      .prog_we       (host_prog_we),
      .prog_addr     (host_prog_addr),
      .prog_wdata    (host_prog_wdata),
      .prog_rdata    (host_prog_rdata),
      .prog_rvalid   (host_prog_rvalid),
      .trace_req     (host_trace_req),
      .trace_we      (host_trace_we),
      .trace_addr    (host_trace_addr),
      .trace_wdata   (host_trace_wdata),
      .trace_rdata   (host_trace_rdata),
      .trace_rvalid  (host_trace_rvalid),
      .reg_we        (reg_we),
      .reg_re        (reg_re),
      .reg_addr      (reg_addr),
      .reg_wdata     (reg_wdata),
      .reg_rdata     (reg_rdata),
      .fifo_push_en  (host_fifo_push_en),
      .fifo_pop_en   (host_fifo_pop_en),
      .fifo_tid      (host_fifo_tid),
      .fifo_wdata    (host_fifo_wdata),
      .fifo_rdata    (host_fifo_rdata),
      .soft_rst_pulse(spi_soft_rst)
  );

  // ---------------------------------------------------------------------------
  // System Control Registers & Shared 60 MHz Timestamp Counter
  // ---------------------------------------------------------------------------
  logic [31:0] sys_ctrl;
  logic [31:0] irq_en;
  logic [31:0] irq_sts;
  logic [31:0] ts_cnt;
  logic [9:0]  init_pc_reg [0:3];

  wire core_run           = sys_ctrl[0];
  wire [3:0] thread_en    = sys_ctrl[4:1];
  wire host_sram_override = sys_ctrl[10];

  wire core_rst_n  = rst_n && !spi_soft_rst && !sys_ctrl[8];
  wire phy_rst_n   = rst_n && !spi_soft_rst && !sys_ctrl[11];
  wire mitm_rst_n  = rst_n && !spi_soft_rst && !sys_ctrl[12];
  wire trace_rst_n = rst_n && !spi_soft_rst && !sys_ctrl[13];

  // Address region decode
  wire reg_hit_phy   = (reg_addr >= REG_PHY_BASE) && (reg_addr < REG_PHY_BASE + 10'h040);
  wire reg_hit_mitm  = (reg_addr >= REG_MITM_CTRL) && (reg_addr < REG_MITM_CTRL + 10'h010);
  wire reg_hit_trace = (reg_addr >= REG_TRACE_CTRL) && (reg_addr < REG_TRACE_CTRL + 10'h010);
  wire reg_hit_xbar;

  // Subsystem wires
  logic [31:0] phy_reg_rdata;
  logic [31:0] mitm_reg_rdata;
  logic [31:0] trace_reg_rdata;
  logic [31:0] xbar_reg_rdata;

  logic [3:0]  thread_halted;
  logic [3:0]  thread_waiting;
  logic [3:0]  thread_irq_pulse;
  logic [31:0] thread_irq_code_packed;
  logic [39:0] thread_cur_pc_packed;
  logic [11:0] thread_flags_packed;
  logic [3:0]  thread_tx_full;
  logic [3:0]  thread_tx_empty;
  logic [3:0]  thread_rx_full;
  logic [3:0]  thread_rx_empty;
  logic [31:0] thread_evt_pend_packed;
  logic [15:0] thread_fifo_lvl_packed;

  logic [3:0]   phy_lane_busy;
  logic [127:0] phy_rx_packed;
  logic [127:0] phy_sts_packed;
  logic [31:0]  phy_evt_packed;
  logic [3:0]   phy_rx_strobe;
  logic [3:0]   phy_arb_lost_irq;
  logic [3:0]   phy_tx_out;
  logic [3:0]   phy_tx_oe;
  logic [3:0]   phy_tx_out2;
  logic [3:0]   phy_tx_oe2;

  logic        mitm_out;
  logic        mitm_oe;
  logic        mitm_trig_pulse;
  logic        mitm_trig_latched;
  logic [31:0] mitm_sts;

  logic [7:0]  replay_out;
  logic        replay_oe;
  logic        trace_full;
  logic        trace_wrapped;
  logic        trace_full_irq;

  logic [NUM_PROTO_PINS-1:0] proto_in;
  logic [3:0]  thread_pin_out;
  logic [3:0]  thread_pin_oe;
  logic [3:0]  phy_rx_raw;
  logic [3:0]  phy_diff_raw;
  logic [3:0]  phy_ext_clk_raw;
  logic [5:0]  uo_proto_out;

  wire irq_pending = |(irq_sts & irq_en);

  // Assign Tiny Tapeout outputs
  assign uo_out = {uo_proto_out, irq_pending, spi_miso};

  // Core init PC write pulses
  logic [3:0]  init_pc_we;
  logic [39:0] init_pc_packed;
  assign init_pc_packed = {init_pc_reg[3], init_pc_reg[2], init_pc_reg[1], init_pc_reg[0]};

  integer k;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sys_ctrl   <= 32'h0;
      irq_en     <= 32'h0;
      irq_sts    <= 32'h0;
      ts_cnt     <= 32'h0;
      init_pc_we <= 4'b0;
      for (k = 0; k < 4; k = k + 1) init_pc_reg[k] <= 10'd0;
    end else if (spi_soft_rst) begin
      sys_ctrl   <= 32'h0;
      irq_en     <= 32'h0;
      irq_sts    <= 32'h0;
      ts_cnt     <= 32'h0;
      init_pc_we <= 4'b0;
    end else begin
      init_pc_we <= 4'b0;

      // Clear self-clearing soft-reset control pulses after 1 cycle
      sys_ctrl[8]  <= 1'b0;
      sys_ctrl[9]  <= 1'b0;
      sys_ctrl[11] <= 1'b0;
      sys_ctrl[12] <= 1'b0;
      sys_ctrl[13] <= 1'b0;

      // Shared 60 MHz timestamp counter
      if (sys_ctrl[9]) ts_cnt <= 32'h0;
      else             ts_cnt <= ts_cnt + 32'd1;

      // Latch IRQ sources
      irq_sts[3:0] <= irq_sts[3:0] | thread_irq_pulse;
      irq_sts[7:4] <= irq_sts[7:4] | phy_arb_lost_irq;
      irq_sts[8]   <= irq_sts[8]   | mitm_trig_pulse;
      irq_sts[9]   <= irq_sts[9]   | trace_full_irq;

      if (reg_we) begin
        case (reg_addr)
          REG_SYS_CTRL:   sys_ctrl <= reg_wdata;
          REG_IRQ_ENABLE: irq_en   <= reg_wdata;
          REG_IRQ_STATUS: irq_sts  <= irq_sts & ~reg_wdata; // W1C
          default: begin
            if (reg_addr >= REG_THREAD_PC_BASE && reg_addr < REG_THREAD_PC_BASE + 10'd4) begin
              init_pc_reg[reg_addr[1:0]] <= reg_wdata[9:0];
              init_pc_we[reg_addr[1:0]]  <= 1'b1;
            end
          end
        endcase
      end
    end
  end

  // Unified register readback mux
  wire [31:0] sys_status = {
      16'd0,
      irq_pending,       // [15]
      trace_wrapped,     // [14]
      trace_full,        // [13]
      mitm_trig_latched, // [12]
      phy_lane_busy,     // [11:8]
      thread_waiting,    // [7:4]
      thread_halted      // [3:0]
  };

  always_comb begin
    reg_rdata = 32'h0;
    if (reg_hit_phy) begin
      reg_rdata = phy_reg_rdata;
    end else if (reg_hit_mitm) begin
      reg_rdata = mitm_reg_rdata;
    end else if (reg_hit_trace) begin
      reg_rdata = trace_reg_rdata;
    end else if (reg_hit_xbar) begin
      reg_rdata = xbar_reg_rdata;
    end else begin
      case (reg_addr)
        REG_SYS_CTRL:   reg_rdata = sys_ctrl;
        REG_SYS_STATUS: reg_rdata = sys_status;
        REG_IRQ_ENABLE: reg_rdata = irq_en;
        REG_IRQ_STATUS: reg_rdata = irq_sts;
        REG_TS_LO:      reg_rdata = ts_cnt;
        REG_IRQ_CODE:   reg_rdata = thread_irq_code_packed;
        default: begin
          if (reg_addr >= REG_THREAD_PC_BASE && reg_addr < REG_THREAD_PC_BASE + 10'd4) begin
            reg_rdata = {22'd0, init_pc_reg[reg_addr[1:0]]};
          end else if (reg_addr >= REG_THREAD_STS_BASE && reg_addr < REG_THREAD_STS_BASE + 10'd4) begin
            reg_rdata = {
                13'd0,
                thread_halted[reg_addr[1:0]],
                thread_waiting[reg_addr[1:0]],
                thread_flags_packed[reg_addr[1:0]*3 +: 3],
                thread_tx_full[reg_addr[1:0]],
                thread_tx_empty[reg_addr[1:0]],
                thread_rx_full[reg_addr[1:0]],
                thread_rx_empty[reg_addr[1:0]],
                thread_cur_pc_packed[reg_addr[1:0]*10 +: 10]
            };
          end else if (reg_addr >= REG_THREAD_FLV_BASE && reg_addr < REG_THREAD_FLV_BASE + 10'd4) begin
            reg_rdata = {28'd0, thread_fifo_lvl_packed[reg_addr[1:0]*4 +: 4]};
          end else if (reg_addr >= REG_THREAD_EVT_BASE && reg_addr < REG_THREAD_EVT_BASE + 10'd4) begin
            reg_rdata = {24'd0, thread_evt_pend_packed[reg_addr[1:0]*8 +: 8]};
          end
        end
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Program / Data SRAM (1024x32 single-port macro)
  // ---------------------------------------------------------------------------
  logic        prog_sram_en, prog_sram_we, prog_sram_re;
  logic [9:0]  prog_sram_addr;
  logic [31:0] prog_sram_bm, prog_sram_din, prog_sram_dout;

  sram_1024x32 u_prog_sram (
      .clk (clk),
      .en  (prog_sram_en),
      .we  (prog_sram_we),
      .re  (prog_sram_re),
      .addr(prog_sram_addr),
      .bm  (prog_sram_bm),
      .din (prog_sram_din),
      .dout(prog_sram_dout)
  );

  // ---------------------------------------------------------------------------
  // 4-Thread Barrel-Processed Core
  // ---------------------------------------------------------------------------
  logic        core_phy_cmd_valid;
  logic [1:0]  core_phy_cmd_lane;
  logic [31:0] core_phy_cmd_word;
  logic        core_phy_cfg_we;
  logic [1:0]  core_phy_cfg_lane;
  logic [3:0]  core_phy_cfg_off;
  logic [31:0] core_phy_cfg_wdata;
  logic        core_phy_tx_we;
  logic [1:0]  core_phy_tx_lane;
  logic [31:0] core_phy_tx_wdata;
  logic        core_trace_marker_we;
  logic [15:0] core_trace_marker_data;

  barrel_core u_core (
      .clk                   (clk),
      .rst_n                 (core_rst_n),
      .core_run              (core_run),
      .thread_en             (thread_en),
      .host_sram_override    (host_sram_override),
      .ts_cnt                (ts_cnt),
      .init_pc_we            (init_pc_we),
      .init_pc_packed        (init_pc_packed),
      .host_prog_req         (host_prog_req),
      .host_prog_we          (host_prog_we),
      .host_prog_addr        (host_prog_addr),
      .host_prog_wdata       (host_prog_wdata),
      .host_prog_rdata       (host_prog_rdata),
      .host_prog_rvalid      (host_prog_rvalid),
      .host_fifo_push_en     (host_fifo_push_en),
      .host_fifo_pop_en      (host_fifo_pop_en),
      .host_fifo_tid         (host_fifo_tid),
      .host_fifo_wdata       (host_fifo_wdata),
      .host_fifo_rdata       (host_fifo_rdata),
      .sram_en               (prog_sram_en),
      .sram_we               (prog_sram_we),
      .sram_re               (prog_sram_re),
      .sram_addr             (prog_sram_addr),
      .sram_bm               (prog_sram_bm),
      .sram_din              (prog_sram_din),
      .sram_dout             (prog_sram_dout),
      .proto_in              (proto_in),
      .thread_pin_out        (thread_pin_out),
      .thread_pin_oe         (thread_pin_oe),
      .phy_cmd_valid         (core_phy_cmd_valid),
      .phy_cmd_lane          (core_phy_cmd_lane),
      .phy_cmd_word          (core_phy_cmd_word),
      .phy_cfg_we            (core_phy_cfg_we),
      .phy_cfg_lane          (core_phy_cfg_lane),
      .phy_cfg_off           (core_phy_cfg_off),
      .phy_cfg_wdata         (core_phy_cfg_wdata),
      .phy_tx_we             (core_phy_tx_we),
      .phy_tx_lane           (core_phy_tx_lane),
      .phy_tx_wdata          (core_phy_tx_wdata),
      .phy_rx_packed         (phy_rx_packed),
      .phy_sts_packed        (phy_sts_packed),
      .phy_evt_packed        (phy_evt_packed),
      .mitm_trig_pulse       (mitm_trig_pulse),
      .mitm_sts              (mitm_sts),
      .trace_marker_we       (core_trace_marker_we),
      .trace_marker_data     (core_trace_marker_data),
      .thread_halted         (thread_halted),
      .thread_waiting        (thread_waiting),
      .thread_irq_pulse      (thread_irq_pulse),
      .thread_irq_code_packed(thread_irq_code_packed),
      .thread_cur_pc_packed  (thread_cur_pc_packed),
      .thread_flags_packed   (thread_flags_packed),
      .thread_tx_full        (thread_tx_full),
      .thread_tx_empty       (thread_tx_empty),
      .thread_rx_full        (thread_rx_full),
      .thread_rx_empty       (thread_rx_empty),
      .thread_evt_pend_packed(thread_evt_pend_packed),
      .thread_fifo_lvl_packed(thread_fifo_lvl_packed)
  );

  // ---------------------------------------------------------------------------
  // PHY Fabric (Arbitrate host register writes vs barrel core writes; host wins)
  // ---------------------------------------------------------------------------
  wire        host_phy_we     = reg_we && reg_hit_phy;
  wire [1:0]  host_phy_lane   = reg_addr[5:4];
  wire [3:0]  host_phy_off    = reg_addr[3:0];
  wire        host_phy_cmd_we = host_phy_we && (host_phy_off == PHY_OFF_CMD);

  wire        eff_phy_cfg_we  = host_phy_we ? (host_phy_off != PHY_OFF_CMD) : core_phy_cfg_we;
  wire [1:0]  eff_phy_cfg_ln  = (host_phy_we || !core_phy_cfg_we) ? host_phy_lane : core_phy_cfg_lane;
  wire [3:0]  eff_phy_cfg_off = (host_phy_we || !core_phy_cfg_we) ? host_phy_off  : core_phy_cfg_off;
  wire [31:0] eff_phy_cfg_dat = host_phy_we ? reg_wdata     : core_phy_cfg_wdata;

  logic [3:0]  phy_cmd_vec;
  logic [31:0] phy_cmd_word_eff;
  logic [3:0]  phy_tx_we_vec;

  always_comb begin
    phy_cmd_vec      = 4'b0;
    phy_cmd_word_eff = host_phy_cmd_we ? reg_wdata : core_phy_cmd_word;
    if (host_phy_cmd_we) begin
      phy_cmd_vec[host_phy_lane] = 1'b1;
    end else if (core_phy_cmd_valid) begin
      phy_cmd_vec[core_phy_cmd_lane] = 1'b1;
    end

    phy_tx_we_vec = 4'b0;
    if (core_phy_tx_we) begin
      phy_tx_we_vec[core_phy_tx_lane] = 1'b1;
    end
  end

  phy_fabric u_phy (
      .clk              (clk),
      .rst_n            (phy_rst_n),
      .cfg_we           (eff_phy_cfg_we),
      .cfg_lane         (eff_phy_cfg_ln),
      .cfg_off          (eff_phy_cfg_off),
      .cfg_wdata        (eff_phy_cfg_dat),
      .rd_lane          (host_phy_lane),
      .rd_off           (host_phy_off),
      .cfg_rdata        (phy_reg_rdata),
      .cmd_valid        (phy_cmd_vec),
      .cmd_word         (phy_cmd_word_eff),
      .tx_data_we       (phy_tx_we_vec),
      .tx_data_wdata    (core_phy_tx_wdata),
      .rx_pin_raw       (phy_rx_raw),
      .rx_diff_raw      (phy_diff_raw),
      .ext_clk_raw      (phy_ext_clk_raw),
      .tx_out           (phy_tx_out),
      .tx_oe            (phy_tx_oe),
      .tx_out2          (phy_tx_out2),
      .tx_oe2           (phy_tx_oe2),
      .rx_data_packed   (phy_rx_packed),
      .status_packed    (phy_sts_packed),
      .evt_pulses_packed(phy_evt_packed),
      .rx_sample_strobe (phy_rx_strobe),
      .arb_lost_irq     (phy_arb_lost_irq),
      .lane_busy        (phy_lane_busy)
  );

  // ---------------------------------------------------------------------------
  // Inline MitM & Pattern Trigger Engine
  // ---------------------------------------------------------------------------
  mitm_trigger u_mitm (
      .clk           (clk),
      .rst_n         (mitm_rst_n),
      .cfg_we        (reg_we && reg_hit_mitm),
      .cfg_off       (reg_addr[2:0]),
      .cfg_wdata     (reg_wdata),
      .cfg_rdata     (mitm_reg_rdata),
      .proto_in      (proto_in),
      .phy_rx_strobe (phy_rx_strobe),
      .mitm_out      (mitm_out),
      .mitm_oe       (mitm_oe),
      .trig_pulse_o  (mitm_trig_pulse),
      .trig_latched_o(mitm_trig_latched),
      .status_o      (mitm_sts)
  );

  // ---------------------------------------------------------------------------
  // Trace / Packet Buffer SRAM (1024x16 single-port macro) & RLE Engine
  // ---------------------------------------------------------------------------
  logic        tr_sram_en, tr_sram_we, tr_sram_re;
  logic [9:0]  tr_sram_addr;
  logic [15:0] tr_sram_bm, tr_sram_din, tr_sram_dout;

  sram_1024x16 u_trace_sram (
      .clk (clk),
      .en  (tr_sram_en),
      .we  (tr_sram_we),
      .re  (tr_sram_re),
      .addr(tr_sram_addr),
      .bm  (tr_sram_bm),
      .din (tr_sram_din),
      .dout(tr_sram_dout)
  );

  rle_trace_engine u_trace (
      .clk            (clk),
      .rst_n          (trace_rst_n),
      .cfg_we         (reg_we && reg_hit_trace),
      .cfg_off        (reg_addr[2:0]),
      .cfg_wdata      (reg_wdata),
      .cfg_rdata      (trace_reg_rdata),
      .host_req       (host_trace_req),
      .host_we        (host_trace_we),
      .host_addr      (host_trace_addr),
      .host_wdata     (host_trace_wdata),
      .host_rdata     (host_trace_rdata),
      .host_rvalid    (host_trace_rvalid),
      .proto_in       (proto_in),
      .phy_tx_out     (phy_tx_out),
      .phy_tx_oe      (phy_tx_oe),
      .mitm_trig_pulse(mitm_trig_pulse),
      .marker_we      (core_trace_marker_we),
      .marker_data    (core_trace_marker_data),
      .replay_out     (replay_out),
      .replay_oe      (replay_oe),
      .sram_en        (tr_sram_en),
      .sram_we        (tr_sram_we),
      .sram_re        (tr_sram_re),
      .sram_addr      (tr_sram_addr),
      .sram_bm        (tr_sram_bm),
      .sram_din       (tr_sram_din),
      .sram_dout      (tr_sram_dout),
      .trace_full_o   (trace_full),
      .trace_wrapped_o(trace_wrapped),
      .trace_full_irq_o(trace_full_irq)
  );

  // ---------------------------------------------------------------------------
  // 19-Pin Protocol I/O Crossbar
  // ---------------------------------------------------------------------------
  io_crossbar u_xbar (
      .clk            (clk),
      .rst_n          (rst_n),
      .cfg_we         (reg_we),
      .cfg_addr       (reg_addr),
      .cfg_wdata      (reg_wdata),
      .cfg_rdata      (xbar_reg_rdata),
      .cfg_addr_hit   (reg_hit_xbar),
      .uio_in         (uio_in),
      .uio_out        (uio_out),
      .uio_oe         (uio_oe),
      .ui_proto_in    (ui_in[7:3]),
      .uo_proto_out   (uo_proto_out),
      .proto_in       (proto_in),
      .phy_tx_out     (phy_tx_out),
      .phy_tx_oe      (phy_tx_oe),
      .phy_tx_out2    (phy_tx_out2),
      .phy_tx_oe2     (phy_tx_oe2),
      .thread_pin_out (thread_pin_out),
      .thread_pin_oe  (thread_pin_oe),
      .mitm_out       (mitm_out),
      .mitm_oe        (mitm_oe),
      .replay_out     (replay_out),
      .replay_oe      (replay_oe),
      .phy_rx_raw     (phy_rx_raw),
      .phy_diff_raw   (phy_diff_raw),
      .phy_ext_clk_raw(phy_ext_clk_raw)
  );

  wire _unused = &{reg_re, 1'b0};

endmodule

`default_nettype wire
