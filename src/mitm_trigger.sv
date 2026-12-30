// SPDX-License-Identifier: Apache-2.0
// Inline Man-in-the-Middle (MitM), Pattern Trigger & Fault-Injection Engine
//
// Routes selected input pin IN -> Engine -> OUT with deterministic low latency.
// Supports:
//   - Programmable 1..32-bit pattern matcher with mask
//   - Sample clock source: every sys_clk, ext pin rise/fall, or PHY RX sample strobe
//   - Skip-match counter & delay counter before firing action
//   - Real-time bus surgery actions:
//       0 = Trigger only (sniffing / trace start)
//       1 = Bit flip (invert signal)
//       2 = Force 0 (ACK suppression / drop bit)
//       3 = Force 1 (CRC corrupt / dominant suppression)
//       4 = Cycle-exact runt pulse / glitch injection
//       5 = Payload substitution (shift out 32-bit sub_data)

`default_nettype none

module mitm_trigger #(
    parameter int NUM_PROTO_PINS = 19
) (
    input  logic                      clk,
    input  logic                      rst_n,

    // Register interface (offset 0..5 from REG_MITM_CTRL)
    input  logic                      cfg_we,
    input  logic [2:0]                cfg_off,
    input  logic [31:0]               cfg_wdata,
    output logic [31:0]               cfg_rdata,

    // Protocol pins & PHY strobes
    input  logic [NUM_PROTO_PINS-1:0] proto_in,
    input  logic [3:0]                phy_rx_strobe,

    // Inline output to crossbar
    output logic                      mitm_out,
    output logic                      mitm_oe,

    // Trigger outputs
    output logic                      trig_pulse_o,
    output logic                      trig_latched_o,
    output logic [31:0]               status_o
);

`include "proto_emu_defs.svh"

  // Configuration registers
  logic [31:0] ctrl_reg;
  logic [31:0] len_delay_reg;
  logic [31:0] pattern_reg;
  logic [31:0] mask_reg;
  logic [31:0] sub_data_reg;

  wire        en           = ctrl_reg[0];
  wire        single_shot  = ctrl_reg[2];
  wire [4:0]  in_sel       = ctrl_reg[8:4];
  wire [4:0]  clk_sel      = ctrl_reg[13:9];
  wire [1:0]  sample_mode  = ctrl_reg[15:14]; // 0=every clk, 1=clk rise, 2=clk fall, 3=phy strobe
  wire [1:0]  phy_st_sel   = ctrl_reg[17:16];
  wire [2:0]  action       = ctrl_reg[20:18];
  wire        action_unit  = ctrl_reg[21];    // 0=sys clocks, 1=sample strobes
  wire        lsb_first    = ctrl_reg[22];

  wire [4:0]  match_len_m1 = len_delay_reg[4:0];
  wire [7:0]  delay_cfg    = len_delay_reg[15:8];
  wire [7:0]  action_len   = len_delay_reg[23:16];
  wire [7:0]  skip_cfg     = len_delay_reg[31:24];

  // Live pin selection
  localparam logic [4:0] NUM_PROTO_PINS_5B = 5'd19;
  wire in_bit  = (in_sel < NUM_PROTO_PINS_5B) ? proto_in[in_sel] : 1'b0;
  wire clk_pin = (clk_sel < NUM_PROTO_PINS_5B) ? proto_in[clk_sel] : 1'b0;

  logic clk_pin_prev;
  wire  clk_rise =  clk_pin && !clk_pin_prev;
  wire  clk_fall = !clk_pin &&  clk_pin_prev;

  logic sample_tick;
  always_comb begin
    case (sample_mode)
      2'd0:    sample_tick = 1'b1;
      2'd1:    sample_tick = clk_rise;
      2'd2:    sample_tick = clk_fall;
      2'd3:    sample_tick = phy_rx_strobe[phy_st_sel];
      default: sample_tick = 1'b0;
    endcase
  end

  // Match length mask
  function logic [31:0] make_len_mask(input logic [4:0] lm1);
    integer k;
    for (k = 0; k < 32; k = k + 1) begin
      make_len_mask[k] = (k <= {27'd0, lm1}) ? 1'b1 : 1'b0;
    end
  endfunction

  // Runtime state
  logic        armed;
  logic        trig_latched;
  logic        trig_pulse_q;
  logic [7:0]  trig_count;
  logic [31:0] shift_win;
  logic [31:0] next_win;
  logic [31:0] eff_mask;
  logic        match_hit;

  logic [7:0]  skip_cnt;
  logic        delay_active;
  logic [7:0]  delay_cnt;
  logic        act_active;
  logic [7:0]  act_cnt;
  logic [31:0] sub_shreg;

  always_comb begin
    if (lsb_first) begin
      next_win = (shift_win >> 1) | ({31'd0, in_bit} << match_len_m1);
    end else begin
      next_win = (shift_win << 1) | {31'd0, in_bit};
    end
    eff_mask  = mask_reg & make_len_mask(match_len_m1);
    match_hit = ((next_win & eff_mask) == (pattern_reg & eff_mask)) && (eff_mask != 32'h0);
  end

  // Low-latency combinational inline output surgery
  logic act_tick;
  assign act_tick = action_unit ? sample_tick : 1'b1;

  always_comb begin
    mitm_out = in_bit;
    mitm_oe  = en;
    if (en && act_active) begin
      case (action)
        MITM_ACT_TRIG_ONLY: mitm_out = in_bit;
        MITM_ACT_BIT_FLIP:  mitm_out = !in_bit;
        MITM_ACT_FORCE_0:   mitm_out = 1'b0;
        MITM_ACT_FORCE_1:   mitm_out = 1'b1;
        MITM_ACT_GLITCH:    mitm_out = !in_bit; // inverted runt pulse for action_len clocks
        MITM_ACT_SUB_DATA:  mitm_out = lsb_first ? sub_shreg[0] : sub_shreg[31];
        default:            mitm_out = in_bit;
      endcase
    end
  end

  assign trig_pulse_o   = trig_pulse_q;
  assign trig_latched_o = trig_latched;
  assign status_o       = {
      shift_win[15:0], // [31:16]
      trig_count,      // [15:8]
      4'b0,
      in_bit,          // [3]
      armed,           // [2]
      act_active,      // [1]
      trig_latched     // [0]
  };

  always_comb begin
    case (cfg_off)
      3'd0:    cfg_rdata = ctrl_reg;
      3'd1:    cfg_rdata = len_delay_reg;
      3'd2:    cfg_rdata = pattern_reg;
      3'd3:    cfg_rdata = mask_reg;
      3'd4:    cfg_rdata = sub_data_reg;
      3'd5:    cfg_rdata = status_o;
      default: cfg_rdata = 32'h0;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctrl_reg      <= 32'h0;
      len_delay_reg <= 32'h0;
      pattern_reg   <= 32'h0;
      mask_reg      <= 32'h0;
      sub_data_reg  <= 32'h0;

      clk_pin_prev  <= 1'b0;
      armed         <= 1'b0;
      trig_latched  <= 1'b0;
      trig_pulse_q  <= 1'b0;
      trig_count    <= 8'd0;
      shift_win     <= 32'h0;

      skip_cnt      <= 8'd0;
      delay_active  <= 1'b0;
      delay_cnt     <= 8'd0;
      act_active    <= 1'b0;
      act_cnt       <= 8'd0;
      sub_shreg     <= 32'h0;
    end else begin
      trig_pulse_q <= 1'b0;
      clk_pin_prev <= clk_pin;

      if (cfg_we) begin
        case (cfg_off)
          3'd0: begin
            ctrl_reg <= cfg_wdata & ~32'h0080_0008; // clear WO rearm/clr_trig bits
            if (cfg_wdata[1] || cfg_wdata[3]) begin
              armed     <= 1'b1;
              skip_cnt  <= skip_cfg;
              shift_win <= 32'h0;
            end
            if (cfg_wdata[23]) begin
              trig_latched <= 1'b0;
              trig_count   <= 8'd0;
            end
          end
          3'd1: len_delay_reg <= cfg_wdata;
          3'd2: pattern_reg   <= cfg_wdata;
          3'd3: mask_reg      <= cfg_wdata;
          3'd4: sub_data_reg  <= cfg_wdata;
          default: ;
        endcase
      end

      if (!en) begin
        delay_active <= 1'b0;
        act_active   <= 1'b0;
        shift_win    <= 32'h0;
      end else begin
        // Pattern matching on sample ticks
        if (sample_tick) begin
          shift_win <= next_win;

          if (armed && !delay_active && !act_active && match_hit) begin
            if (skip_cnt != 8'd0) begin
              skip_cnt <= skip_cnt - 8'd1;
            end else begin
              trig_pulse_q <= 1'b1;
              trig_latched <= 1'b1;
              trig_count   <= trig_count + 8'd1;
              if (single_shot) begin
                armed <= 1'b0;
              end else begin
                skip_cnt <= skip_cfg;
              end

              if (action != MITM_ACT_TRIG_ONLY) begin
                if (delay_cfg != 8'd0) begin
                  delay_active <= 1'b1;
                  delay_cnt    <= delay_cfg;
                end else begin
                  act_active <= 1'b1;
                  act_cnt    <= (action_len == 8'd0) ? 8'd1 : action_len;
                  sub_shreg  <= sub_data_reg;
                end
              end
            end
          end
        end

        // Delay countdown
        if (delay_active && act_tick) begin
          if (delay_cnt <= 8'd1) begin
            delay_active <= 1'b0;
            act_active   <= 1'b1;
            act_cnt      <= (action_len == 8'd0) ? 8'd1 : action_len;
            sub_shreg    <= sub_data_reg;
          end else begin
            delay_cnt <= delay_cnt - 8'd1;
          end
        end

        // Active surgery countdown
        if (act_active && act_tick) begin
          if (action == MITM_ACT_SUB_DATA) begin
            if (lsb_first) sub_shreg <= sub_shreg >> 1;
            else           sub_shreg <= sub_shreg << 1;
          end
          if (act_cnt <= 8'd1) begin
            act_active <= 1'b0;
            act_cnt    <= 8'd0;
          end else begin
            act_cnt <= act_cnt - 8'd1;
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
