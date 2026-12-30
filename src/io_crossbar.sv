// SPDX-License-Identifier: Apache-2.0
// Lightweight 19-Pin Protocol I/O Crossbar
//
// Pin index mapping:
//   proto[7:0]   <-> uio[7:0]     (8 bidirectional pins, full OE control)
//   proto[12:8]  <-- ui_in[7:3]   (5 dedicated input pins)
//   proto[18:13] --> uo_out[7:2]  (6 dedicated output pins)
//
// Output source select (5-bit code per output pin, bit[5]=invert):
//   0..3   : PHY lane 0..3 primary TX (tx_out, tx_oe)
//   4..7   : PHY lane 0..3 secondary/diff/clk (tx_out2, tx_oe2)
//   8..11  : Barrel thread 0..3 direct GPIO (pin_out, pin_oe)
//   12     : MitM inline output (mitm_out, mitm_oe)
//   13..20 : RLE Replay channel 0..7 (replay_out[0..7], oe=replay_oe)
//   30     : Constant 0 (OE=1)
//   31     : Hi-Z (OE=0, default on reset)

`default_nettype none

module io_crossbar #(
    parameter int NUM_PROTO_PINS = 19
) (
    input  logic        clk,
    input  logic        rst_n,

    // Register interface
    input  logic        cfg_we,
    input  logic [9:0]  cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        cfg_addr_hit,

    // Physical protocol pins (excluding Host SPI ui_in[2:0] & uo_out[1:0])
    input  logic [7:0]  uio_in,
    output logic [7:0]  uio_out,
    output logic [7:0]  uio_oe,
    input  logic [4:0]  ui_proto_in,
    output logic [5:0]  uo_proto_out,

    // Combined 19-bit input bus for all subsystems
    output logic [NUM_PROTO_PINS-1:0] proto_in,

    // Subsystem outputs
    input  logic [3:0]  phy_tx_out,
    input  logic [3:0]  phy_tx_oe,
    input  logic [3:0]  phy_tx_out2,
    input  logic [3:0]  phy_tx_oe2,
    input  logic [3:0]  thread_pin_out,
    input  logic [3:0]  thread_pin_oe,
    input  logic        mitm_out,
    input  logic        mitm_oe,
    input  logic [7:0]  replay_out,
    input  logic        replay_oe,

    // Muxed inputs to PHY lanes
    output logic [3:0]  phy_rx_raw,
    output logic [3:0]  phy_diff_raw,
    output logic [3:0]  phy_ext_clk_raw
);

`include "proto_emu_defs.svh"

  // Per-output-pin source select: [4:0]=src, [5]=invert
  logic [5:0]  uio_sel [0:7];
  logic [5:0]  uo_sel  [0:5];
  // Per-PHY-lane RX selects: [4:0]=rx, [12:8]=diff, [20:16]=ext_clk
  logic [20:0] phy_rx_sel [0:3];

  assign proto_in = {6'b0, ui_proto_in, uio_in};

  // Address decode helpers
  wire hit_uio    = (cfg_addr >= REG_XBAR_UIO_BASE)    && (cfg_addr < REG_XBAR_UIO_BASE + 10'd8);
  wire hit_uo     = (cfg_addr >= REG_XBAR_UO_BASE)     && (cfg_addr < REG_XBAR_UO_BASE  + 10'd6);
  wire hit_phy_rx = (cfg_addr >= REG_XBAR_PHY_RX_BASE) && (cfg_addr < REG_XBAR_PHY_RX_BASE + 10'd4);
  assign cfg_addr_hit = hit_uio || hit_uo || hit_phy_rx;

  integer k;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (k = 0; k < 8; k = k + 1) uio_sel[k]    <= 6'd31; // Hi-Z default
      for (k = 0; k < 6; k = k + 1) uo_sel[k]     <= 6'd30; // Drive 0 default
      for (k = 0; k < 4; k = k + 1) phy_rx_sel[k] <= 21'd0;
    end else if (cfg_we) begin
      if (hit_uio) begin
        uio_sel[cfg_addr[2:0]] <= cfg_wdata[5:0];
      end else if (hit_uo) begin
        uo_sel[cfg_addr - REG_XBAR_UO_BASE] <= cfg_wdata[5:0];
      end else if (hit_phy_rx) begin
        phy_rx_sel[cfg_addr[1:0]] <= cfg_wdata[20:0];
      end
    end
  end

  always_comb begin
    cfg_rdata = 32'h0;
    if (hit_uio)         cfg_rdata = {26'd0, uio_sel[cfg_addr[2:0]]};
    else if (hit_uo)     cfg_rdata = {26'd0, uo_sel[cfg_addr - REG_XBAR_UO_BASE]};
    else if (hit_phy_rx) cfg_rdata = {11'd0, phy_rx_sel[cfg_addr[1:0]]};
  end

  // Pack all 32 possible output sources into flat vectors for clean,
  // simulator- and synthesis-exact sensitivity.
  logic [31:0] src_val;
  logic [31:0] src_oe;

  always_comb begin
    src_val = 32'h0;
    src_oe  = 32'h0;
    src_val[3:0]   = phy_tx_out;
    src_oe[3:0]    = phy_tx_oe;
    src_val[7:4]   = phy_tx_out2;
    src_oe[7:4]    = phy_tx_oe2;
    src_val[11:8]  = thread_pin_out;
    src_oe[11:8]   = thread_pin_oe;
    src_val[12]    = mitm_out;
    src_oe[12]     = mitm_oe;
    src_val[20:13] = replay_out;
    src_oe[20:13]  = {8{replay_oe}};
    src_val[30]    = 1'b0;
    src_oe[30]     = 1'b1;
    src_val[31]    = 1'b0;
    src_oe[31]     = 1'b0;
  end

  localparam logic [4:0] NUM_PROTO_PINS_5B = 5'd19;
  genvar gi;
  generate
    for (gi = 0; gi < 8; gi = gi + 1) begin : g_uio
      wire [4:0] s = uio_sel[gi][4:0];
      wire       v = src_val[s];
      assign uio_out[gi] = uio_sel[gi][5] ? ~v : v;
      assign uio_oe[gi]  = src_oe[s];
    end
    for (gi = 0; gi < 6; gi = gi + 1) begin : g_uo
      wire [4:0] s = uo_sel[gi][4:0];
      wire       v = src_val[s];
      assign uo_proto_out[gi] = src_oe[s] ? (uo_sel[gi][5] ? ~v : v) : 1'b0;
    end
    for (gi = 0; gi < 4; gi = gi + 1) begin : g_prx
      wire [4:0] s_rx   = phy_rx_sel[gi][4:0];
      wire [4:0] s_diff = phy_rx_sel[gi][12:8];
      wire [4:0] s_clk  = phy_rx_sel[gi][20:16];
      assign phy_rx_raw[gi]      = (s_rx   < NUM_PROTO_PINS_5B) ? proto_in[s_rx]   : 1'b0;
      assign phy_diff_raw[gi]    = (s_diff < NUM_PROTO_PINS_5B) ? proto_in[s_diff] : 1'b0;
      assign phy_ext_clk_raw[gi] = (s_clk  < NUM_PROTO_PINS_5B) ? proto_in[s_clk]  : 1'b0;
    end
  endgenerate

endmodule

`default_nettype wire
