// SPDX-License-Identifier: Apache-2.0
// Single 60 MHz Programmable Streaming PHY Lane
//
// Features:
//   - 1..32-bit programmable shift length + automatic OE turnaround (keep / Hi-Z K clks / RX / OD)
//   - Cross-lane clock/strobe/start ganging
//   - Pre-stuff / post-destuff generic 1..32-bit CRC/LFSR (MSB-first or LSB-first reflected)
//     with optional auto-append on TX and residue/CRC_ZERO check on RX
//   - Programmable line coding: NRZ, NRZI, Manchester (IEEE 802.3), Differential (+ SE0 force)
//   - Automatic run-length bit stuffing/destuffing (CAN identical-N or USB consecutive-1s-N)
//     with on-demand stuff-bypass control
//   - Fractional edge-tracking DPLL with programmable modulus (zero jitter for integer divs
//     like 10BASE-T 10 Mbps @ 60 MHz, USB LS 1.5 Mbps @ 60 MHz, CAN 1 Mbps @ 60 MHz)
//   - Hardware TX-vs-RX collision / arbitration-loss detector (CAN & I2C)

`default_nettype none

module phy_lane
  import proto_emu_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // Register interface (writes from host or barrel core)
    input  logic        cfg_we,
    input  logic [3:0]  cfg_off,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,

    // Command strobe (from host PHY_CMD reg or barrel core PHY_CMD instr)
    input  logic        cmd_valid,
    input  logic [31:0] cmd_word,

    // Direct TX data write (from barrel core FIFO_PUSH to PHY)
    input  logic        tx_data_we,
    input  logic [31:0] tx_data_wdata,

    // Live outputs/inputs to crossbar
    input  logic        rx_pin_raw,
    input  logic        rx_diff_raw,   // Companion pin (D-) for SE0 detection
    input  logic        ext_clk_raw,   // Optional external clock for slave SPI/JTAG/SWD
    output logic        tx_out,
    output logic        tx_oe,
    output logic        tx_out2,       // Companion diff output (~tx_out), SE0, or bit clock
    output logic        tx_oe2,

    // Cross-lane ganging outputs (when this lane is master)
    output logic        gang_bit_strobe_o,
    output logic        gang_half_strobe_o,
    output logic        gang_rx_sample_o,
    output logic        gang_start_tx_o,
    output logic        gang_start_rx_o,
    output logic        gang_clk_phase_o,

    // Cross-lane ganging inputs (muxed from selected master lane)
    input  logic        gang_bit_strobe_i,
    input  logic        gang_half_strobe_i,
    input  logic        gang_rx_sample_i,
    input  logic        gang_start_tx_i,
    input  logic        gang_start_rx_i,
    input  logic        gang_clk_phase_i,

    // Status & event outputs
    output logic [31:0] rx_data_o,
    output logic [31:0] status_o,
    output logic [7:0]  evt_pulses_o,
    output logic        rx_sample_strobe_o,
    output logic        arb_lost_irq_o
);

  // ---------------------------------------------------------------------------
  // Configuration Registers
  // ---------------------------------------------------------------------------
  logic [31:0] cfg0;
  logic [31:0] dpll_im;       // [15:0]=nco_inc, [31:16]=nco_mod (0 -> 65536)
  logic [31:0] dpll_ph;       // [15:0]=sample_phase, [23:16]=resync_step, [31:24]=hiz_clks
  logic [31:0] crc_poly;
  logic [31:0] crc_init;
  logic [31:0] crc_xorout;
  logic [31:0] crc_state;
  logic [31:0] tx_data_reg;
  logic [31:0] rx_data_reg;

  // Decoded cfg0 fields
  wire [1:0] line_mode       = cfg0[1:0];
  wire       lsb_first       = cfg0[2];
  wire       stuff_en        = cfg0[3];
  wire [3:0] stuff_n         = cfg0[7:4];
  wire       stuff_mode      = cfg0[8];   // 0=identical levels (CAN), 1=consecutive 1s (USB)
  wire       open_drain      = cfg0[9];
  wire       arb_en          = cfg0[10];
  wire       manch_pol       = cfg0[11];
  wire       se0_force       = cfg0[12];
  wire       gang_en         = cfg0[13];
  wire       edge_mode_rise  = cfg0[16];
  wire       edge_mode_fall  = cfg0[17];
  wire       soft_resync     = cfg0[18];
  wire       rx_sync_bypass  = cfg0[19];
  wire       crc_en          = cfg0[20];
  wire       crc_ref_mode    = cfg0[21];  // 0=MSB-first, 1=LSB-first reflected
  wire       crc_ref_out     = cfg0[22];
  wire       crc_auto_append = cfg0[23];
  wire [4:0] crc_width_m1    = cfg0[28:24];
  wire       clk_mode_ext    = cfg0[30];
  wire       lane_en         = cfg0[31];

  wire [15:0] nco_inc        = dpll_im[15:0];
  wire [15:0] nco_mod        = dpll_im[31:16]; // 0 means mod 65536
  wire [15:0] sample_phase   = dpll_ph[15:0];
  wire [7:0]  resync_step    = dpll_ph[23:16];
  wire [7:0]  hiz_clks_cfg   = dpll_ph[31:24];

  // Width mask helper for 1..32-bit CRC
  function automatic logic [31:0] width_mask(input logic [4:0] wm1);
    integer k;
    for (k = 0; k < 32; k = k + 1) begin
      width_mask[k] = (k <= {27'd0, wm1}) ? 1'b1 : 1'b0;
    end
  endfunction

  // Bit-reverse lower (wm1+1) bits
  function automatic logic [31:0] ref_crc_bits(input logic [31:0] v, input logic [4:0] wm1);
    integer k;
    logic [31:0] res;
    res = 32'd0;
    for (k = 0; k < 32; k = k + 1) begin
      if (k <= {27'd0, wm1}) begin
        res[k] = v[wm1 - k[4:0]];
      end
    end
    ref_crc_bits = res;
  endfunction

  // Single-bit CRC update step (MSB-first or LSB-first reflected)
  function automatic logic [31:0] crc_step(
      input logic [31:0] state_in,
      input logic        bit_in,
      input logic [31:0] poly,
      input logic [4:0]  wm1,
      input logic        ref_mode
  );
    logic        fb;
    logic [31:0] mask;
    mask = width_mask(wm1);
    if (ref_mode) begin
      // LSB-first reflected (use reflected poly in crc_poly)
      fb       = state_in[0] ^ bit_in;
      crc_step = ((state_in >> 1) ^ (fb ? poly : 32'h0)) & mask;
    end else begin
      // MSB-first standard
      fb       = state_in[wm1] ^ bit_in;
      crc_step = ((state_in << 1) ^ (fb ? poly : 32'h0)) & mask;
    end
  endfunction

  wire [31:0] crc_mask = width_mask(crc_width_m1);
  wire [31:0] crc_readout = (crc_ref_out ? ref_crc_bits(crc_state, crc_width_m1) : crc_state)
                            ^ (crc_xorout & crc_mask);
  wire        crc_is_zero = ((crc_state & crc_mask) == 32'h0);

  // ---------------------------------------------------------------------------
  // RX Input Synchronization & Edge Detection
  // ---------------------------------------------------------------------------
  logic [2:0] rx_sync;
  logic [1:0] rx_diff_sync;
  logic [2:0] ext_clk_sync;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_sync      <= 3'b111;
      rx_diff_sync <= 2'b00;
      ext_clk_sync <= 3'b000;
    end else begin
      rx_sync      <= {rx_sync[1:0], rx_pin_raw};
      rx_diff_sync <= {rx_diff_sync[0], rx_diff_raw};
      ext_clk_sync <= {ext_clk_sync[1:0], ext_clk_raw};
    end
  end

  wire rx_in_eff      = rx_sync_bypass ? rx_pin_raw : rx_sync[1];
  wire rx_in_prev     = rx_sync_bypass ? rx_sync[0] : rx_sync[2];
  wire rx_diff_eff    = rx_sync_bypass ? rx_diff_raw : rx_diff_sync[1];
  wire rx_edge_rise   = (!rx_in_prev &&  rx_in_eff);
  wire rx_edge_fall   = ( rx_in_prev && !rx_in_eff);
  wire rx_edge_match  = (edge_mode_rise && rx_edge_rise) || (edge_mode_fall && rx_edge_fall);
  wire ext_clk_rise   = (ext_clk_sync[2:1] == 2'b01);
  wire se0_det        = (line_mode == LINE_DIFF) && (!rx_in_eff && !rx_diff_eff);

  // ---------------------------------------------------------------------------
  // Fractional Edge-Tracking DPLL (supports mod-65536 OR exact mod-M!)
  // ---------------------------------------------------------------------------
  logic [16:0] phase_acc;
  logic [16:0] phase_sum;
  logic [16:0] mod_val;
  logic [16:0] half_mod;
  logic        local_bit_strobe;
  logic        local_half_strobe;
  logic        local_sample_strobe;
  logic        local_clk_phase;
  logic        dpll_lock_q;
  logic [3:0]  lock_edge_cnt;

  always_comb begin
    mod_val   = (nco_mod == 16'd0) ? 17'd65536 : {1'b0, nco_mod};
    half_mod  = mod_val >> 1;
    phase_sum = phase_acc + {1'b0, (nco_inc == 16'd0 ? 16'd1 : nco_inc)};
  end

  wire tx_active_any;
  wire rx_active_any;

  // Compute local strobes (combinational wrap detection for 0-cycle half-bit accuracy)
  always_comb begin
    local_bit_strobe    = 1'b0;
    local_half_strobe   = 1'b0;
    local_sample_strobe = 1'b0;
    local_clk_phase     = (phase_acc >= half_mod);

    if (clk_mode_ext) begin
      local_bit_strobe    = ext_clk_rise;
      local_half_strobe   = ext_clk_rise;
      local_sample_strobe = ext_clk_rise;
      local_clk_phase     = ext_clk_sync[1];
    end else if (lane_en) begin
      if (phase_sum >= mod_val) begin
        local_bit_strobe = 1'b1;
      end
      if ((phase_acc < half_mod) && (phase_sum >= half_mod)) begin
        local_half_strobe = 1'b1;
      end
      if ((phase_acc < {1'b0, sample_phase}) && (phase_sum >= {1'b0, sample_phase})) begin
        local_sample_strobe = 1'b1;
      end else if ((sample_phase == 16'd0) && local_bit_strobe) begin
        local_sample_strobe = 1'b1;
      end
    end
  end

  // Effective strobes (own vs ganged from master lane)
  wire eff_bit_strobe    = gang_en ? gang_bit_strobe_i  : local_bit_strobe;
  wire eff_half_strobe   = gang_en ? gang_half_strobe_i : local_half_strobe;
  wire eff_sample_strobe = gang_en ? gang_rx_sample_i   : local_sample_strobe;
  wire eff_clk_phase     = gang_en ? gang_clk_phase_i   : local_clk_phase;

  assign gang_bit_strobe_o  = local_bit_strobe;
  assign gang_half_strobe_o = local_half_strobe;
  assign gang_rx_sample_o   = local_sample_strobe;
  assign gang_clk_phase_o   = local_clk_phase;
  assign rx_sample_strobe_o = eff_sample_strobe;

  // ---------------------------------------------------------------------------
  // Active Shift State
  // ---------------------------------------------------------------------------
  logic        tx_busy;
  logic        rx_busy;
  logic        hiz_busy;
  logic [7:0]  hiz_cnt;
  logic [4:0]  cmd_len_m1;
  logic [1:0]  cmd_oe_act;
  logic        cmd_crc_freeze;
  logic        cmd_stuff_bypass;
  logic        cmd_diff_clk_out;
  logic        cmd_rx_after_hiz;
  logic        tx_in_crc_phase;
  logic [5:0]  bit_cnt;       // bits shifted so far (payload)
  logic [5:0]  crc_bit_cnt;   // CRC bits shifted during auto-append
  logic [31:0] tx_shreg;
  logic [31:0] rx_shreg;

  // Stuffer / Destuffer / Line coder state
  logic [3:0]  tx_run_cnt;
  logic        tx_last_bit;
  logic        tx_stuff_pend;
  logic        tx_stuff_val;
  logic        nrzi_tx_state;
  logic        tx_cur_raw_bit;    // Pre-line-code bit (after stuffing)
  logic        tx_driven_q;       // Current driven line level
  logic        tx_oe_q;
  logic        tx_manch_phase;    // 0=first half, 1=second half

  logic [3:0]  rx_run_cnt;
  logic        rx_last_bit;
  logic        rx_expect_stuff;
  logic        nrzi_rx_prev;
  logic        manch_first_half;
  logic        manch_have_first;

  // Sticky status flags
  logic        st_shift_done;
  logic        st_rx_ready;
  logic        st_arb_lost;
  logic        st_stuff_err;

  // Pulse outputs
  logic        p_shift_done;
  logic        p_rx_ready;
  logic        p_arb_lost;
  logic        p_stuff_err;
  logic        p_dpll_lock;
  logic        p_start_tx;
  logic        p_start_rx;

  assign tx_active_any   = tx_busy;
  assign rx_active_any   = rx_busy;
  // Combinational start pulses ensure master & ganged slave start on exact same clock edge
  assign gang_start_tx_o = cmd_valid && c_tx_start && lane_en;
  assign gang_start_rx_o = cmd_valid && c_rx_start && lane_en;

  // Command fields
  wire [4:0] c_len_m1      = cmd_word[4:0];
  wire [1:0] c_oe_act      = cmd_word[6:5];
  wire       c_tx_start    = cmd_word[7];
  wire       c_rx_start    = cmd_word[8];
  wire       c_crc_rst     = cmd_word[9];
  wire       c_crc_freeze  = cmd_word[10];
  wire       c_stuff_byp   = cmd_word[11];
  wire       c_clr_evt     = cmd_word[12];
  wire       c_force_hiz   = cmd_word[13];
  wire       c_diff_clk    = cmd_word[14];

  wire trigger_tx = (cmd_valid && c_tx_start) || (gang_en && gang_start_tx_i);
  wire trigger_rx = (cmd_valid && c_rx_start) || (gang_en && gang_start_rx_i);

  // Next TX unstuffed bit from shift register (or CRC register during auto-append)
  logic tx_next_payload_bit;
  always_comb begin
    if (tx_in_crc_phase) begin
      tx_next_payload_bit = crc_ref_mode ? crc_state[0] : crc_state[crc_width_m1];
    end else begin
      tx_next_payload_bit = lsb_first ? tx_shreg[0] : tx_shreg[cmd_len_m1];
    end
  end

  // Combinational line output driving
  always_comb begin
    if (se0_force && (line_mode == LINE_DIFF)) begin
      tx_out  = 1'b0;
      tx_out2 = 1'b0;
      tx_oe   = tx_oe_q;
      tx_oe2  = tx_oe_q;
    end else if (open_drain) begin
      // Open-drain: drive 0 with OE=1; release to Hi-Z (OE=0) for logic 1
      tx_out  = 1'b0;
      tx_oe   = tx_oe_q && !tx_driven_q;
      tx_out2 = cmd_diff_clk_out ? eff_clk_phase : 1'b0;
      tx_oe2  = cmd_diff_clk_out ? tx_oe_q : (tx_oe_q && tx_driven_q);
    end else begin
      tx_out  = tx_driven_q;
      tx_oe   = tx_oe_q;
      if (line_mode == LINE_DIFF) begin
        tx_out2 = !tx_driven_q;
        tx_oe2  = tx_oe_q;
      end else if (cmd_diff_clk_out) begin
        tx_out2 = eff_clk_phase;
        tx_oe2  = tx_oe_q;
      end else begin
        tx_out2 = 1'b0;
        tx_oe2  = 1'b0;
      end
    end
  end

  // Register readback mux
  always_comb begin
    case (cfg_off)
      PHY_OFF_CFG0:       cfg_rdata = cfg0;
      PHY_OFF_DPLL_IM:    cfg_rdata = dpll_im;
      PHY_OFF_DPLL_PH:    cfg_rdata = dpll_ph;
      PHY_OFF_CRC_POLY:   cfg_rdata = crc_poly;
      PHY_OFF_CRC_INIT:   cfg_rdata = crc_init;
      PHY_OFF_CRC_XOROUT: cfg_rdata = crc_xorout;
      PHY_OFF_CRC_STATE:  cfg_rdata = crc_readout;
      PHY_OFF_TX_DATA:    cfg_rdata = tx_data_reg;
      PHY_OFF_RX_DATA:    cfg_rdata = rx_data_reg;
      PHY_OFF_STATUS:     cfg_rdata = status_o;
      default:            cfg_rdata = 32'h0;
    endcase
  end

  assign rx_data_o = rx_data_reg;
  assign status_o  = {
      16'h0,
      bit_cnt,          // [15:10]
      se0_det,          // [9]
      dpll_lock_q,      // [8]
      st_stuff_err,     // [7]
      st_arb_lost,      // [6]
      crc_is_zero,      // [5]
      st_rx_ready,      // [4]
      st_shift_done,    // [3]
      hiz_busy,         // [2]
      rx_busy,          // [1]
      tx_busy           // [0]
  };
  assign evt_pulses_o = {
      1'b0,             // [7] MITM_TRIG handled at core level
      se0_det,          // [6]
      p_dpll_lock,      // [5]
      p_stuff_err,      // [4]
      p_arb_lost,       // [3]
      crc_is_zero,      // [2]
      p_rx_ready,       // [1]
      p_shift_done      // [0]
  };
  assign arb_lost_irq_o = p_arb_lost;

  // ---------------------------------------------------------------------------
  // Sequential PHY Logic
  // ---------------------------------------------------------------------------
  logic tx_bit_to_encode;
  logic do_stuff_now;
  logic next_rx_bit;
  logic rx_decoded_bit;
  logic rx_have_decoded;
  logic [31:0] rx_shreg_next;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cfg0             <= 32'h0;
      dpll_im          <= {16'd60, 16'd1};
      dpll_ph          <= {8'd1, 8'd2, 16'd30};
      crc_poly         <= 32'h0000_4599; // CAN CRC-15 default example
      crc_init         <= 32'h0;
      crc_xorout       <= 32'h0;
      crc_state        <= 32'h0;
      tx_data_reg      <= 32'h0;
      rx_data_reg      <= 32'h0;

      phase_acc        <= 17'd0;
      dpll_lock_q      <= 1'b0;
      lock_edge_cnt    <= 4'd0;

      tx_busy          <= 1'b0;
      rx_busy          <= 1'b0;
      hiz_busy         <= 1'b0;
      hiz_cnt          <= 8'd0;
      cmd_len_m1       <= 5'd7;
      cmd_oe_act       <= OE_KEEP;
      cmd_crc_freeze   <= 1'b0;
      cmd_stuff_bypass <= 1'b0;
      cmd_diff_clk_out <= 1'b0;
      cmd_rx_after_hiz <= 1'b0;
      tx_in_crc_phase  <= 1'b0;
      bit_cnt          <= 6'd0;
      crc_bit_cnt      <= 6'd0;
      tx_shreg         <= 32'h0;
      rx_shreg         <= 32'h0;

      tx_run_cnt       <= 4'd0;
      tx_last_bit      <= 1'b1;
      tx_stuff_pend    <= 1'b0;
      tx_stuff_val     <= 1'b0;
      nrzi_tx_state    <= 1'b1;
      tx_cur_raw_bit   <= 1'b1;
      tx_driven_q      <= 1'b1;
      tx_oe_q          <= 1'b0;
      tx_manch_phase   <= 1'b0;

      rx_run_cnt       <= 4'd0;
      rx_last_bit      <= 1'b1;
      rx_expect_stuff  <= 1'b0;
      nrzi_rx_prev     <= 1'b1;
      manch_first_half <= 1'b0;
      manch_have_first <= 1'b0;

      st_shift_done    <= 1'b0;
      st_rx_ready      <= 1'b0;
      st_arb_lost      <= 1'b0;
      st_stuff_err     <= 1'b0;

      p_shift_done     <= 1'b0;
      p_rx_ready       <= 1'b0;
      p_arb_lost       <= 1'b0;
      p_stuff_err      <= 1'b0;
      p_dpll_lock      <= 1'b0;
      p_start_tx       <= 1'b0;
      p_start_rx       <= 1'b0;
    end else begin
      // Single-cycle pulse defaults
      p_shift_done <= 1'b0;
      p_rx_ready   <= 1'b0;
      p_arb_lost   <= 1'b0;
      p_stuff_err  <= 1'b0;
      p_dpll_lock  <= 1'b0;
      p_start_tx   <= 1'b0;
      p_start_rx   <= 1'b0;

      // Config register writes
      if (cfg_we) begin
        case (cfg_off)
          PHY_OFF_CFG0:       cfg0        <= cfg_wdata;
          PHY_OFF_DPLL_IM:    dpll_im     <= cfg_wdata;
          PHY_OFF_DPLL_PH:    dpll_ph     <= cfg_wdata;
          PHY_OFF_CRC_POLY:   crc_poly    <= cfg_wdata;
          PHY_OFF_CRC_INIT: begin
            crc_init  <= cfg_wdata;
            crc_state <= cfg_wdata & crc_mask;
          end
          PHY_OFF_CRC_XOROUT: crc_xorout  <= cfg_wdata;
          PHY_OFF_CRC_STATE:  crc_state   <= cfg_wdata & crc_mask;
          PHY_OFF_TX_DATA:    tx_data_reg <= cfg_wdata;
          PHY_OFF_STATUS: begin
            // Write-1-to-clear sticky status bits [7:3]
            if (cfg_wdata[3]) st_shift_done <= 1'b0;
            if (cfg_wdata[4]) st_rx_ready   <= 1'b0;
            if (cfg_wdata[6]) st_arb_lost   <= 1'b0;
            if (cfg_wdata[7]) st_stuff_err  <= 1'b0;
          end
          default: ;
        endcase
      end

      if (tx_data_we) begin
        tx_data_reg <= tx_data_wdata;
      end

      // DPLL Phase Accumulator
      if (lane_en && !clk_mode_ext && !gang_en) begin
        if (rx_busy && rx_edge_match) begin
          // Edge-tracking re-synchronization
          if (!soft_resync) begin
            phase_acc <= 17'd0;
          end else if (phase_acc >= half_mod) begin
            // Early edge -> advance slightly toward mod_val
            if (phase_acc + {9'd0, resync_step} >= mod_val)
              phase_acc <= 17'd0;
            else
              phase_acc <= phase_acc + {9'd0, resync_step};
          end else begin
            // Late edge -> retard slightly toward 0
            if (phase_acc > {9'd0, resync_step})
              phase_acc <= phase_acc - {9'd0, resync_step};
            else
              phase_acc <= 17'd0;
          end
          if (lock_edge_cnt < 4'd3) begin
            lock_edge_cnt <= lock_edge_cnt + 4'd1;
          end else if (!dpll_lock_q) begin
            dpll_lock_q <= 1'b1;
            p_dpll_lock <= 1'b1;
          end
        end else if (trigger_tx || trigger_rx) begin
          phase_acc <= 17'd0;
        end else if (phase_sum >= mod_val) begin
          phase_acc <= phase_sum - mod_val;
        end else begin
          phase_acc <= phase_sum;
        end
      end else if (!lane_en) begin
        phase_acc     <= 17'd0;
        dpll_lock_q   <= 1'b0;
        lock_edge_cnt <= 4'd0;
      end

      // Explicit command handling
      if (cmd_valid) begin
        if (c_clr_evt) begin
          st_shift_done <= 1'b0;
          st_rx_ready   <= 1'b0;
          st_arb_lost   <= 1'b0;
          st_stuff_err  <= 1'b0;
        end
        if (c_crc_rst) begin
          crc_state <= crc_init & crc_mask;
        end
        if (c_force_hiz) begin
          tx_oe_q  <= 1'b0;
          tx_busy  <= 1'b0;
          hiz_busy <= 1'b0;
        end
        cmd_len_m1       <= c_len_m1;
        cmd_oe_act       <= c_oe_act;
        cmd_crc_freeze   <= c_crc_freeze;
        cmd_stuff_bypass <= c_stuff_byp;
        cmd_diff_clk_out <= c_diff_clk;
      end

      // Start TX (from own command or ganged master)
      if (trigger_tx && lane_en) begin
        tx_busy         <= 1'b1;
        rx_busy         <= 1'b0;
        hiz_busy        <= 1'b0;
        tx_oe_q         <= 1'b1;
        tx_shreg        <= tx_data_reg;
        bit_cnt         <= 6'd0;
        crc_bit_cnt     <= 6'd0;
        tx_in_crc_phase <= 1'b0;
        tx_stuff_pend   <= 1'b0;
        tx_run_cnt      <= 4'd0;
        tx_manch_phase  <= 1'b0;
        p_start_tx      <= 1'b1;
      end else if (trigger_rx && lane_en) begin
        rx_busy          <= 1'b1;
        tx_busy          <= 1'b0;
        hiz_busy         <= 1'b0;
        tx_oe_q          <= 1'b0;
        rx_shreg         <= 32'h0;
        bit_cnt          <= 6'd0;
        rx_run_cnt       <= 4'd0;
        rx_expect_stuff  <= 1'b0;
        manch_have_first <= 1'b0;
        p_start_rx       <= 1'b1;
      end

      // Hi-Z Turnaround Countdown
      if (hiz_busy) begin
        if (hiz_cnt == 8'd0 || hiz_cnt == 8'd1) begin
          hiz_busy      <= 1'b0;
          hiz_cnt       <= 8'd0;
          st_shift_done <= 1'b1;
          p_shift_done  <= 1'b1;
          if (cmd_rx_after_hiz) begin
            rx_busy          <= 1'b1;
            cmd_rx_after_hiz <= 1'b0;
            bit_cnt          <= 6'd0;
            rx_shreg         <= 32'h0;
          end
        end else begin
          hiz_cnt <= hiz_cnt - 8'd1;
        end
      end

      // -----------------------------------------------------------------------
      // TX Collision / Arbitration-Loss Detector (CAN / I2C)
      // -----------------------------------------------------------------------
      if (tx_busy && arb_en && eff_sample_strobe) begin
        if (tx_driven_q && !rx_in_eff) begin
          // Lost arbitration: immediately release bus to recessive / Hi-Z!
          tx_oe_q     <= 1'b0;
          tx_driven_q <= 1'b1;
          tx_busy     <= 1'b0;
          st_arb_lost <= 1'b1;
          p_arb_lost  <= 1'b1;
        end
      end

      // -----------------------------------------------------------------------
      // TX Streaming Path (full 60 MHz, stepped on bit/half strobes)
      // -----------------------------------------------------------------------
      if (tx_busy) begin
        // Manchester second-half transition
        if (line_mode == LINE_MANCH && eff_half_strobe && !tx_manch_phase) begin
          tx_manch_phase <= 1'b1;
          tx_driven_q    <= tx_cur_raw_bit ^ manch_pol;
        end

        if (eff_bit_strobe) begin
          tx_manch_phase <= 1'b0;

          // Check if we need to insert a stuffed bit (pauses shifter & CRC!)
          if (tx_stuff_pend && stuff_en && !cmd_stuff_bypass) begin
            tx_bit_to_encode = tx_stuff_val;
            tx_stuff_pend    <= 1'b0;
            tx_run_cnt       <= 4'd1;
            tx_last_bit      <= tx_stuff_val;
          end else begin
            tx_bit_to_encode = tx_next_payload_bit;

            // Pre-stuff generic CRC tap (only on unstuffed payload bits)
            if (!tx_in_crc_phase && crc_en && !cmd_crc_freeze) begin
              crc_state <= crc_step(crc_state, tx_next_payload_bit, crc_poly, crc_width_m1, crc_ref_mode);
            end else if (tx_in_crc_phase) begin
              // Shift out CRC bits
              if (crc_ref_mode) crc_state <= crc_state >> 1;
              else              crc_state <= (crc_state << 1) & crc_mask;
            end

            // Advance shifter
            if (!tx_in_crc_phase) begin
              if (lsb_first) tx_shreg <= tx_shreg >> 1;
              else           tx_shreg <= tx_shreg << 1;
              bit_cnt <= bit_cnt + 6'd1;
            end else begin
              crc_bit_cnt <= crc_bit_cnt + 6'd1;
            end

            // Update run-length counter for automatic stuffing
            if (stuff_en && !cmd_stuff_bypass && stuff_n != 4'd0) begin
              if (stuff_mode) begin
                // USB mode: count consecutive 1s; insert 0 after stuff_n ones
                if (tx_next_payload_bit == 1'b1) begin
                  if (tx_run_cnt + 4'd1 >= stuff_n) begin
                    tx_stuff_pend <= 1'b1;
                    tx_stuff_val  <= 1'b0;
                    tx_run_cnt    <= 4'd0;
                  end else begin
                    tx_run_cnt <= tx_run_cnt + 4'd1;
                  end
                end else begin
                  tx_run_cnt <= 4'd0;
                end
              end else begin
                // CAN mode: count identical consecutive levels; insert opposite
                if (bit_cnt != 6'd0 && tx_next_payload_bit == tx_last_bit) begin
                  if (tx_run_cnt + 4'd1 >= stuff_n) begin
                    tx_stuff_pend <= 1'b1;
                    tx_stuff_val  <= !tx_next_payload_bit;
                    tx_run_cnt    <= 4'd0;
                  end else begin
                    tx_run_cnt <= tx_run_cnt + 4'd1;
                  end
                end else begin
                  tx_run_cnt <= 4'd1;
                end
              end
              tx_last_bit <= tx_next_payload_bit;
            end

            // Check completion of payload (and optional CRC auto-append)
            if (!tx_in_crc_phase && (bit_cnt == {1'b0, cmd_len_m1})) begin
              if (crc_auto_append && crc_en && !cmd_crc_freeze) begin
                tx_in_crc_phase <= 1'b1;
                crc_bit_cnt     <= 6'd0;
              end else begin
                // Finished shift! Apply post-shift OE action
                tx_busy <= 1'b0;
                case (cmd_oe_act)
                  OE_KEEP: begin
                    st_shift_done <= 1'b1;
                    p_shift_done  <= 1'b1;
                  end
                  OE_HIZ_DELAY: begin
                    tx_oe_q <= 1'b0;
                    if (hiz_clks_cfg != 8'd0) begin
                      hiz_busy         <= 1'b1;
                      hiz_cnt          <= hiz_clks_cfg;
                      cmd_rx_after_hiz <= 1'b0;
                    end else begin
                      st_shift_done <= 1'b1;
                      p_shift_done  <= 1'b1;
                    end
                  end
                  OE_SWITCH_RX: begin
                    tx_oe_q       <= 1'b0;
                    rx_busy       <= 1'b1;
                    bit_cnt       <= 6'd0;
                    rx_shreg      <= 32'h0;
                    st_shift_done <= 1'b1;
                    p_shift_done  <= 1'b1;
                  end
                  OE_OPEN_DRAIN: begin
                    tx_oe_q       <= 1'b0;
                    tx_driven_q   <= 1'b1;
                    st_shift_done <= 1'b1;
                    p_shift_done  <= 1'b1;
                  end
                endcase
              end
            end else if (tx_in_crc_phase && (crc_bit_cnt == {1'b0, crc_width_m1})) begin
              tx_in_crc_phase <= 1'b0;
              tx_busy         <= 1'b0;
              case (cmd_oe_act)
                OE_KEEP: begin
                  st_shift_done <= 1'b1;
                  p_shift_done  <= 1'b1;
                end
                OE_HIZ_DELAY: begin
                  tx_oe_q <= 1'b0;
                  if (hiz_clks_cfg != 8'd0) begin
                    hiz_busy         <= 1'b1;
                    hiz_cnt          <= hiz_clks_cfg;
                    cmd_rx_after_hiz <= 1'b0;
                  end else begin
                    st_shift_done <= 1'b1;
                    p_shift_done  <= 1'b1;
                  end
                end
                OE_SWITCH_RX: begin
                  tx_oe_q       <= 1'b0;
                  rx_busy       <= 1'b1;
                  bit_cnt       <= 6'd0;
                  rx_shreg      <= 32'h0;
                  st_shift_done <= 1'b1;
                  p_shift_done  <= 1'b1;
                end
                OE_OPEN_DRAIN: begin
                  tx_oe_q       <= 1'b0;
                  tx_driven_q   <= 1'b1;
                  st_shift_done <= 1'b1;
                  p_shift_done  <= 1'b1;
                end
              endcase
            end
          end

          // Line Coder (NRZ / NRZI / Manchester first half / Diff)
          tx_cur_raw_bit <= tx_bit_to_encode;
          case (line_mode)
            LINE_NRZ, LINE_DIFF: begin
              tx_driven_q <= tx_bit_to_encode;
            end
            LINE_NRZI: begin
              if (tx_bit_to_encode == 1'b0) begin
                nrzi_tx_state <= !nrzi_tx_state;
                tx_driven_q   <= !nrzi_tx_state;
              end else begin
                tx_driven_q <= nrzi_tx_state;
              end
            end
            LINE_MANCH: begin
              // First half of Manchester bit
              tx_driven_q <= !(tx_bit_to_encode ^ manch_pol);
            end
          endcase
        end
      end

      // -----------------------------------------------------------------------
      // RX Streaming Path (full 60 MHz, stepped on DPLL sample strobe)
      // -----------------------------------------------------------------------
      if (rx_busy && eff_sample_strobe) begin
        next_rx_bit     = rx_in_eff;
        rx_have_decoded = 1'b0;
        rx_decoded_bit  = next_rx_bit;

        case (line_mode)
          LINE_NRZ, LINE_DIFF: begin
            rx_decoded_bit  = next_rx_bit;
            rx_have_decoded = 1'b1;
          end
          LINE_NRZI: begin
            rx_decoded_bit  = (next_rx_bit == nrzi_rx_prev) ? 1'b1 : 1'b0;
            nrzi_rx_prev    <= next_rx_bit;
            rx_have_decoded = 1'b1;
          end
          LINE_MANCH: begin
            if (!manch_have_first) begin
              manch_first_half <= next_rx_bit;
              manch_have_first <= 1'b1;
              rx_have_decoded  = 1'b0;
            end else begin
              // IEEE 802.3: 0->1 is 1, 1->0 is 0 (XOR manch_pol)
              rx_decoded_bit   = (!manch_first_half && next_rx_bit) ^ manch_pol;
              manch_have_first <= 1'b0;
              rx_have_decoded  = 1'b1;
            end
          end
        endcase

        if (rx_have_decoded) begin
          if (rx_expect_stuff && stuff_en && !cmd_stuff_bypass) begin
            // Verify and DROP stuffed bit (never enters shifter or CRC!)
            rx_expect_stuff <= 1'b0;
            if (stuff_mode) begin
              // USB expects a 0 stuff bit
              if (rx_decoded_bit != 1'b0) begin
                st_stuff_err <= 1'b1;
                p_stuff_err  <= 1'b1;
              end
              rx_run_cnt <= 4'd0;
            end else begin
              // CAN expects inverted stuff bit
              if (rx_decoded_bit == rx_last_bit) begin
                st_stuff_err <= 1'b1;
                p_stuff_err  <= 1'b1;
              end
              rx_run_cnt  <= 4'd1;
              rx_last_bit <= rx_decoded_bit;
            end
          end else begin
            // Post-destuff generic CRC tap
            if (crc_en && !cmd_crc_freeze) begin
              crc_state <= crc_step(crc_state, rx_decoded_bit, crc_poly, crc_width_m1, crc_ref_mode);
            end

            // Update destuffer run-length counter
            if (stuff_en && !cmd_stuff_bypass && stuff_n != 4'd0) begin
              if (stuff_mode) begin
                if (rx_decoded_bit == 1'b1) begin
                  if (rx_run_cnt + 4'd1 >= stuff_n) begin
                    rx_expect_stuff <= 1'b1;
                    rx_run_cnt      <= 4'd0;
                  end else begin
                    rx_run_cnt <= rx_run_cnt + 4'd1;
                  end
                end else begin
                  rx_run_cnt <= 4'd0;
                end
              end else begin
                if (bit_cnt != 6'd0 && rx_decoded_bit == rx_last_bit) begin
                  if (rx_run_cnt + 4'd1 >= stuff_n) begin
                    rx_expect_stuff <= 1'b1;
                    rx_run_cnt      <= 4'd0;
                  end else begin
                    rx_run_cnt <= rx_run_cnt + 4'd1;
                  end
                end else begin
                  rx_run_cnt <= 4'd1;
                end
              end
              rx_last_bit <= rx_decoded_bit;
            end

            // Shift into RX register
            if (lsb_first) begin
              rx_shreg_next = (rx_shreg >> 1) | ({31'd0, rx_decoded_bit} << cmd_len_m1);
            end else begin
              rx_shreg_next = (rx_shreg << 1) | {31'd0, rx_decoded_bit};
            end
            rx_shreg <= rx_shreg_next;

            if (bit_cnt == {1'b0, cmd_len_m1}) begin
              rx_data_reg   <= rx_shreg_next;
              rx_busy       <= 1'b0;
              st_rx_ready   <= 1'b1;
              st_shift_done <= 1'b1;
              p_rx_ready    <= 1'b1;
              p_shift_done  <= 1'b1;
            end else begin
              bit_cnt <= bit_cnt + 6'd1;
            end
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
