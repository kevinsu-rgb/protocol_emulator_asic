`default_nettype none
`timescale 1ns / 1ps

/* Standalone unit-test wrapper for sram_1024x32 (behavioral wrapper for
   RM_IHPSG13_1P_1024x32_c2_bm_bist). Provides FST waveform dumping.
*/
module tb_sram_1024x32 ();

  initial begin
    $dumpfile("tb_sram_1024x32.fst");
    $dumpvars(0, tb_sram_1024x32);
    #1;
  end

  reg         clk;
  reg         en;
  reg         we;
  reg         re;
  reg  [9:0]  addr;
  reg  [31:0] bm;
  reg  [31:0] din;
  wire [31:0] dout;

  sram_1024x32 u_dut (
      .clk (clk),
      .en  (en),
      .we  (we),
      .re  (re),
      .addr(addr),
      .bm  (bm),
      .din (din),
      .dout(dout)
  );

endmodule
