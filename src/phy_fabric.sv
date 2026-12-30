// SPDX-License-Identifier: Apache-2.0
// 60 MHz Programmable PHY Fabric (4 Streaming Lanes + Cross-Lane Ganging)

`default_nettype none

module phy_fabric (
    input  logic        clk,
    input  logic        rst_n,

    // Register interface (from host or barrel core; host wins on same cycle)
    input  logic        cfg_we,
    input  logic [1:0]  cfg_lane,
    input  logic [3:0]  cfg_off,
    input  logic [31:0] cfg_wdata,
    input  logic [1:0]  rd_lane,
    input  logic [3:0]  rd_off,
    output logic [31:0] cfg_rdata,

    // Command interface
    input  logic [3:0]  cmd_valid,
    input  logic [31:0] cmd_word,

    // Direct TX data write (from barrel core FIFO_PUSH to PHY)
    input  logic [3:0]  tx_data_we,
    input  logic [31:0] tx_data_wdata,

    // Crossbar I/O
    input  logic [3:0]  rx_pin_raw,
    input  logic [3:0]  rx_diff_raw,
    input  logic [3:0]  ext_clk_raw,
    output logic [3:0]  tx_out,
    output logic [3:0]  tx_oe,
    output logic [3:0]  tx_out2,
    output logic [3:0]  tx_oe2,

    // Packed per-lane outputs to barrel core / MitM / trace
    output logic [127:0] rx_data_packed,
    output logic [127:0] status_packed,
    output logic [31:0]  evt_pulses_packed,
    output logic [3:0]   rx_sample_strobe,
    output logic [3:0]   arb_lost_irq,
    output logic [3:0]   lane_busy
);

`include "proto_emu_defs.svh"

  // Track gang master select per lane (cfg0[15:14])
  logic [1:0] gang_sel [0:3];

  integer gi;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (gi = 0; gi < 4; gi = gi + 1) begin
        gang_sel[gi] <= 2'd0;
      end
    end else if (cfg_we && cfg_off == PHY_OFF_CFG0) begin
      gang_sel[cfg_lane] <= cfg_wdata[15:14];
    end
  end

  logic [3:0]  g_bit_strobe;
  logic [3:0]  g_half_strobe;
  logic [3:0]  g_rx_sample;
  logic [3:0]  g_start_tx;
  logic [3:0]  g_start_rx;
  logic [3:0]  g_clk_phase;
  logic [31:0] lane_rdata [0:3];
  logic [31:0] lane_rx    [0:3];
  logic [31:0] lane_sts   [0:3];
  logic [7:0]  lane_evt   [0:3];

  genvar g;
  generate
    for (g = 0; g < 4; g = g + 1) begin : g_lane
      wire [1:0] m = gang_sel[g];

      phy_lane u_lane (
          .clk                (clk),
          .rst_n              (rst_n),
          .cfg_we             (cfg_we && (cfg_lane == g[1:0])),
          .cfg_off            (cfg_off),
          .cfg_wdata          (cfg_wdata),
          .cfg_rdata          (lane_rdata[g]),
          .cmd_valid          (cmd_valid[g]),
          .cmd_word           (cmd_word),
          .tx_data_we         (tx_data_we[g]),
          .tx_data_wdata      (tx_data_wdata),
          .rx_pin_raw         (rx_pin_raw[g]),
          .rx_diff_raw        (rx_diff_raw[g]),
          .ext_clk_raw        (ext_clk_raw[g]),
          .tx_out             (tx_out[g]),
          .tx_oe              (tx_oe[g]),
          .tx_out2            (tx_out2[g]),
          .tx_oe2             (tx_oe2[g]),
          .gang_bit_strobe_o  (g_bit_strobe[g]),
          .gang_half_strobe_o (g_half_strobe[g]),
          .gang_rx_sample_o   (g_rx_sample[g]),
          .gang_start_tx_o    (g_start_tx[g]),
          .gang_start_rx_o    (g_start_rx[g]),
          .gang_clk_phase_o   (g_clk_phase[g]),
          .gang_bit_strobe_i  (g_bit_strobe[m]),
          .gang_half_strobe_i (g_half_strobe[m]),
          .gang_rx_sample_i   (g_rx_sample[m]),
          .gang_start_tx_i    (g_start_tx[m]),
          .gang_start_rx_i    (g_start_rx[m]),
          .gang_clk_phase_i   (g_clk_phase[m]),
          .rx_data_o          (lane_rx[g]),
          .status_o           (lane_sts[g]),
          .evt_pulses_o       (lane_evt[g]),
          .rx_sample_strobe_o (rx_sample_strobe[g]),
          .arb_lost_irq_o     (arb_lost_irq[g])
      );

      assign rx_data_packed[g*32 +: 32]   = lane_rx[g];
      assign status_packed[g*32 +: 32]    = lane_sts[g];
      assign evt_pulses_packed[g*8 +: 8]  = lane_evt[g];
      assign lane_busy[g]                 = lane_sts[g][0] | lane_sts[g][1] | lane_sts[g][2];
    end
  endgenerate

  // Read mux across the 4 lanes
  always_comb begin
    cfg_rdata = lane_rdata[rd_lane];
  end

endmodule

`default_nettype wire
