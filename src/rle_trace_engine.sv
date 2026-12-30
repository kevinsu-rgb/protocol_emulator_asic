// SPDX-License-Identifier: Apache-2.0
// On-Chip RLE Logic Analyzer & Waveform Replay / Fuzzer Engine
// Backed by single-port 1024x16 SRAM macro (RM_IHPSG13_1P_1024x16_c2_bm_bist).
//
// Entry formats:
//   mode_4ch12b == 0: {sample[7:0], run_count[7:0]}   (8 channels, max 255 clks/entry)
//   mode_4ch12b == 1: {sample[3:0], run_count[11:0]}  (4 channels, max 4095 clks/entry)
//
// Supports:
//   - Immediate or MitM-triggered capture
//   - One-shot stop-on-full or continuous ring buffer
//   - Manual 16-bit marker injection from barrel core
//   - Waveform replay/fuzzer mode (mutated RLE entries loaded over Host SPI)
//   - Host SPI read/write access to all 1024x16 entries

`default_nettype none

module rle_trace_engine #(
    parameter int NUM_PROTO_PINS = 19
) (
    input  logic                      clk,
    input  logic                      rst_n,

    // Register interface (offsets 0..4 from REG_TRACE_CTRL)
    input  logic                      cfg_we,
    input  logic [2:0]                cfg_off,
    input  logic [31:0]               cfg_wdata,
    output logic [31:0]               cfg_rdata,

    // Host Trace SRAM interface
    input  logic                      host_req,
    input  logic                      host_we,
    input  logic [9:0]                host_addr,
    input  logic [15:0]               host_wdata,
    output logic [15:0]               host_rdata,
    output logic                      host_rvalid,

    // Capture sources
    input  logic [NUM_PROTO_PINS-1:0] proto_in,
    input  logic [3:0]                phy_tx_out,
    input  logic [3:0]                phy_tx_oe,
    input  logic                      mitm_trig_pulse,
    input  logic                      marker_we,
    input  logic [15:0]               marker_data,

    // Replay outputs to crossbar
    output logic [7:0]                replay_out,
    output logic                      replay_oe,

    // External 1024x16 SRAM macro interface
    output logic                      sram_en,
    output logic                      sram_we,
    output logic                      sram_re,
    output logic [9:0]                sram_addr,
    output logic [15:0]               sram_bm,
    output logic [15:0]               sram_din,
    input  logic [15:0]               sram_dout,

    // Status / IRQ
    output logic                      trace_full_o,
    output logic                      trace_wrapped_o,
    output logic                      trace_full_irq_o
);

`include "proto_emu_defs.svh"

  logic [31:0] ctrl_reg;
  logic [31:0] range_reg;
  logic [31:0] pin_map_reg;

  wire       cap_en      = ctrl_reg[0];
  wire       wait_trig   = ctrl_reg[1];
  wire       ring_en     = ctrl_reg[2];
  wire       mode_4ch12b = ctrl_reg[3];
  wire       replay_en   = ctrl_reg[4];
  wire       replay_loop = ctrl_reg[5];
  wire [1:0] ch_src_sel  = {ctrl_reg[10], ctrl_reg[7]};
  wire       host_pause  = ctrl_reg[8];
  wire       replay_oe_c = ctrl_reg[9];

  wire [9:0] replay_start = range_reg[9:0];
  wire [9:0] replay_end   = range_reg[25:16];

  // Select 8-bit sample vector
  logic [7:0] sample_raw;
  always_comb begin
    case (ch_src_sel)
      2'd0:    sample_raw = proto_in[7:0];                              // uio[7:0]
      2'd1:    sample_raw = {3'b000, proto_in[12:8]};                   // ui_in[7:3]
      2'd2:    sample_raw = {phy_tx_oe, phy_tx_out};                    // PHY lane activity
      2'd3:    sample_raw = {proto_in[11:8], proto_in[3:0]};            // Mixed UI + UIO
      default: sample_raw = proto_in[7:0];
    endcase
  end

  wire [7:0] sample_mask = (pin_map_reg[7:0] == 8'h00) ? 8'hFF : pin_map_reg[7:0];
  wire [7:0] sample_cur  = sample_raw & sample_mask;

  // Runtime state
  logic        capturing;
  logic        triggered;
  logic        full_q;
  logic        wrapped_q;
  logic        full_irq_q;
  logic [9:0]  wr_ptr;
  logic [10:0] entry_cnt;
  logic [7:0]  prev_sample;
  logic [11:0] run_cnt;
  logic        have_first_sample;

  // Replay state
  logic        replaying;
  logic [9:0]  rd_ptr;
  logic        replay_rd_pipe;
  logic        replay_have_entry;
  logic [7:0]  replay_val_q;
  logic [11:0] replay_cnt_q;
  logic [15:0] replay_next_entry;
  logic        replay_next_valid;

  // Host SRAM arbitration state
  logic        host_req_pend;
  logic        host_req_we_q;
  logic [9:0]  host_req_addr_q;
  logic [15:0] host_req_wdata_q;
  logic        host_rd_pipe;

  // Pending capture write (1-entry buffer so host & marker writes never collide)
  logic        cap_wr_pend;
  logic [15:0] cap_wr_data;

  wire sample_changed = mode_4ch12b
      ? (sample_cur[3:0] != prev_sample[3:0])
      : (sample_cur != prev_sample);
  wire run_maxed = mode_4ch12b
      ? (run_cnt == 12'd4095)
      : (run_cnt == 12'd255);

  wire can_capture = cap_en && !host_pause && !replay_en && (ring_en || !full_q);
  wire cap_active  = can_capture && (!wait_trig || triggered);

  // SRAM arbitration priority: Host (when paused or idle) > Capture write > Replay fetch
  wire grant_host    = host_req_pend && (host_pause || (!cap_wr_pend && !replay_rd_pipe));
  wire grant_cap_wr  = !grant_host && cap_wr_pend;
  wire need_rep_rd   = replay_en && !host_pause && !replay_rd_pipe && !replay_next_valid &&
                       (!replay_have_entry || replay_cnt_q <= 12'd2);
  wire grant_rep_rd  = !grant_host && !grant_cap_wr && need_rep_rd;

  always_comb begin
    sram_en   = 1'b0;
    sram_we   = 1'b0;
    sram_re   = 1'b0;
    sram_addr = 10'd0;
    sram_bm   = 16'hFFFF;
    sram_din  = 16'h0;

    if (grant_host) begin
      sram_en   = 1'b1;
      sram_we   = host_req_we_q;
      sram_re   = !host_req_we_q;
      sram_addr = host_req_addr_q;
      sram_din  = host_req_wdata_q;
    end else if (grant_cap_wr) begin
      sram_en   = 1'b1;
      sram_we   = 1'b1;
      sram_re   = 1'b0;
      sram_addr = wr_ptr;
      sram_din  = cap_wr_data;
    end else if (grant_rep_rd) begin
      sram_en   = 1'b1;
      sram_we   = 1'b0;
      sram_re   = 1'b1;
      sram_addr = rd_ptr;
    end
  end

  assign replay_out       = replay_val_q;
  assign replay_oe        = replay_en && replay_oe_c && replay_have_entry;
  assign trace_full_o     = full_q;
  assign trace_wrapped_o  = wrapped_q;
  assign trace_full_irq_o = full_irq_q;

  wire [31:0] trace_status = {
      7'd0,
      triggered,   // [24]
      replaying,   // [23]
      capturing,   // [22]
      wrapped_q,   // [21]
      full_q,      // [20]
      rd_ptr,      // [19:10]
      wr_ptr       // [9:0]
  };

  always_comb begin
    case (cfg_off)
      3'd0:    cfg_rdata = ctrl_reg;
      3'd1:    cfg_rdata = range_reg;
      3'd2:    cfg_rdata = trace_status;
      3'd3:    cfg_rdata = {21'd0, entry_cnt};
      3'd4:    cfg_rdata = pin_map_reg;
      default: cfg_rdata = 32'h0;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctrl_reg          <= 32'h0;
      range_reg         <= 32'h0;
      pin_map_reg       <= 32'h0;

      capturing         <= 1'b0;
      triggered         <= 1'b0;
      full_q            <= 1'b0;
      wrapped_q         <= 1'b0;
      full_irq_q        <= 1'b0;
      wr_ptr            <= 10'd0;
      entry_cnt         <= 11'd0;
      prev_sample       <= 8'd0;
      run_cnt           <= 12'd1;
      have_first_sample <= 1'b0;

      replaying         <= 1'b0;
      rd_ptr            <= 10'd0;
      replay_rd_pipe    <= 1'b0;
      replay_have_entry <= 1'b0;
      replay_val_q      <= 8'd0;
      replay_cnt_q      <= 12'd0;
      replay_next_entry <= 16'd0;
      replay_next_valid <= 1'b0;

      host_req_pend     <= 1'b0;
      host_req_we_q     <= 1'b0;
      host_req_addr_q   <= 10'd0;
      host_req_wdata_q  <= 16'd0;
      host_rd_pipe      <= 1'b0;
      host_rdata        <= 16'd0;
      host_rvalid       <= 1'b0;

      cap_wr_pend       <= 1'b0;
      cap_wr_data       <= 16'd0;
    end else begin
      full_irq_q  <= 1'b0;
      host_rvalid <= 1'b0;

      // Capture host SRAM requests
      if (host_req) begin
        host_req_pend    <= 1'b1;
        host_req_we_q    <= host_we;
        host_req_addr_q  <= host_addr;
        host_req_wdata_q <= host_wdata;
      end

      // Host read response
      host_rd_pipe <= 1'b0;
      if (host_rd_pipe) begin
        host_rdata  <= sram_dout;
        host_rvalid <= 1'b1;
      end

      // Replay read response
      replay_rd_pipe <= 1'b0;
      if (replay_rd_pipe) begin
        replay_next_entry <= sram_dout;
        replay_next_valid <= 1'b1;
      end

      // Register writes
      if (cfg_we) begin
        case (cfg_off)
          3'd0: begin
            ctrl_reg <= cfg_wdata & ~32'h0000_0040; // clear WO clr_status
            if (cfg_wdata[6]) begin
              wr_ptr            <= 10'd0;
              rd_ptr            <= range_reg[9:0];
              entry_cnt         <= 11'd0;
              full_q            <= 1'b0;
              wrapped_q         <= 1'b0;
              triggered         <= 1'b0;
              have_first_sample <= 1'b0;
              run_cnt           <= 12'd1;
              cap_wr_pend       <= 1'b0;
              replay_have_entry <= 1'b0;
              replay_next_valid <= 1'b0;
            end
            // Reset replay pointer on rising replay_en
            if (cfg_wdata[4] && !ctrl_reg[4]) begin
              rd_ptr            <= range_reg[9:0];
              replay_have_entry <= 1'b0;
              replay_next_valid <= 1'b0;
            end
            // Reset capture init on rising cap_en
            if (cfg_wdata[0] && !ctrl_reg[0]) begin
              have_first_sample <= 1'b0;
              run_cnt           <= 12'd1;
              triggered         <= !cfg_wdata[1];
            end
          end
          3'd1: range_reg   <= cfg_wdata;
          3'd4: pin_map_reg <= cfg_wdata;
          default: ;
        endcase
      end

      // Latch MitM trigger for capture start
      if (cap_en && wait_trig && !triggered && mitm_trig_pulse) begin
        triggered         <= 1'b1;
        have_first_sample <= 1'b0;
        run_cnt           <= 12'd1;
      end

      // Complete SRAM grants
      if (grant_host) begin
        host_req_pend <= 1'b0;
        if (!host_req_we_q) begin
          host_rd_pipe <= 1'b1;
        end
      end

      if (grant_cap_wr) begin
        cap_wr_pend <= 1'b0;
        if (wr_ptr == 10'd1023) begin
          wr_ptr    <= 10'd0;
          wrapped_q <= 1'b1;
          if (!ring_en) begin
            full_q     <= 1'b1;
            full_irq_q <= 1'b1;
          end
        end else begin
          wr_ptr <= wr_ptr + 10'd1;
        end
        if (entry_cnt < 11'd1024) begin
          entry_cnt <= entry_cnt + 11'd1;
        end
      end

      if (grant_rep_rd) begin
        replay_rd_pipe <= 1'b1;
        if (rd_ptr == replay_end) begin
          rd_ptr <= replay_loop ? replay_start : replay_end;
        end else begin
          rd_ptr <= rd_ptr + 10'd1;
        end
      end

      // -----------------------------------------------------------------------
      // RLE Capture State Machine
      // -----------------------------------------------------------------------
      capturing <= cap_active;
      if (marker_we && !host_pause && (ring_en || !full_q)) begin
        cap_wr_pend <= 1'b1;
        cap_wr_data <= marker_data;
      end else if (cap_active) begin
        if (!have_first_sample) begin
          prev_sample       <= sample_cur;
          run_cnt           <= 12'd1;
          have_first_sample <= 1'b1;
        end else if (sample_changed || run_maxed) begin
          cap_wr_pend <= 1'b1;
          if (mode_4ch12b) begin
            cap_wr_data <= {prev_sample[3:0], run_cnt[11:0]};
          end else begin
            cap_wr_data <= {prev_sample, run_cnt[7:0]};
          end
          prev_sample <= sample_cur;
          run_cnt     <= 12'd1;
        end else begin
          run_cnt <= run_cnt + 12'd1;
        end
      end

      // -----------------------------------------------------------------------
      // RLE Replay / Fuzzer State Machine
      // -----------------------------------------------------------------------
      replaying <= replay_en && !host_pause;
      if (!replay_en) begin
        replay_have_entry <= 1'b0;
        replay_next_valid <= 1'b0;
        replay_cnt_q      <= 12'd0;
      end else if (!host_pause) begin
        if (!replay_have_entry) begin
          if (replay_next_valid) begin
            replay_have_entry <= 1'b1;
            replay_next_valid <= 1'b0;
            if (mode_4ch12b) begin
              replay_val_q <= {4'b0, replay_next_entry[15:12]};
              replay_cnt_q <= (replay_next_entry[11:0] == 12'd0) ? 12'd1 : replay_next_entry[11:0];
            end else begin
              replay_val_q <= replay_next_entry[15:8];
              replay_cnt_q <= (replay_next_entry[7:0] == 8'd0) ? 12'd1 : {4'b0, replay_next_entry[7:0]};
            end
          end
        end else begin
          if (replay_cnt_q <= 12'd1) begin
            if (replay_next_valid) begin
              replay_next_valid <= 1'b0;
              if (mode_4ch12b) begin
                replay_val_q <= {4'b0, replay_next_entry[15:12]};
                replay_cnt_q <= (replay_next_entry[11:0] == 12'd0) ? 12'd1 : replay_next_entry[11:0];
              end else begin
                replay_val_q <= replay_next_entry[15:8];
                replay_cnt_q <= (replay_next_entry[7:0] == 8'd0) ? 12'd1 : {4'b0, replay_next_entry[7:0]};
              end
            end else begin
              replay_have_entry <= 1'b0;
            end
          end else begin
            replay_cnt_q <= replay_cnt_q - 12'd1;
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
