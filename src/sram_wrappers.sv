// SPDX-License-Identifier: Apache-2.0
// Synchronous Single-Port SRAM Wrappers for IHP SG13CMOS5L Macros
// Define `USE_IHP_SRAM` during ASIC synthesis/PnR to bind hard macros.

`default_nettype none

module sram_1024x32 (
    input  logic        clk,
    input  logic        en,
    input  logic        we,
    input  logic        re,
    input  logic [9:0]  addr,
    input  logic [31:0] bm,
    input  logic [31:0] din,
    output logic [31:0] dout
);

`ifdef USE_IHP_SRAM
  RM_IHPSG13_1P_1024x32_c2_bm_bist u_macro (
      .A_CLK      (clk),
      .A_MEN      (en),
      .A_WEN      (we),
      .A_REN      (re),
      .A_ADDR     (addr),
      .A_DIN      (din),
      .A_DLY      (1'b1),
      .A_DOUT     (dout),
      .A_BM       (bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(10'b0),
      .A_BIST_DIN (32'b0),
      .A_BIST_BM  (32'b0)
  );
`else
  logic [31:0] mem [0:1023];
  logic [31:0] dout_q;

  always_ff @(posedge clk) begin
    if (en) begin
      if (we) begin
        mem[addr] <= (mem[addr] & ~bm) | (din & bm);
      end
      if (re && !we) begin
        dout_q <= mem[addr];
      end else if (re && we) begin
        // Write-through disabled (matches typical 1P macro undefined/old read)
        dout_q <= (mem[addr] & ~bm) | (din & bm);
      end
    end
  end

  assign dout = dout_q;
`endif

endmodule

module sram_1024x16 (
    input  logic        clk,
    input  logic        en,
    input  logic        we,
    input  logic        re,
    input  logic [9:0]  addr,
    input  logic [15:0] bm,
    input  logic [15:0] din,
    output logic [15:0] dout
);

`ifdef USE_IHP_SRAM
  RM_IHPSG13_1P_1024x16_c2_bm_bist u_macro (
      .A_CLK      (clk),
      .A_MEN      (en),
      .A_WEN      (we),
      .A_REN      (re),
      .A_ADDR     (addr),
      .A_DIN      (din),
      .A_DLY      (1'b1),
      .A_DOUT     (dout),
      .A_BM       (bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(10'b0),
      .A_BIST_DIN (16'b0),
      .A_BIST_BM  (16'b0)
  );
`else
  logic [15:0] mem [0:1023];
  logic [15:0] dout_q;

  always_ff @(posedge clk) begin
    if (en) begin
      if (we) begin
        mem[addr] <= (mem[addr] & ~bm) | (din & bm);
      end
      if (re && !we) begin
        dout_q <= mem[addr];
      end else if (re && we) begin
        dout_q <= (mem[addr] & ~bm) | (din & bm);
      end
    end
  end

  assign dout = dout_q;
`endif

endmodule

`default_nettype wire
