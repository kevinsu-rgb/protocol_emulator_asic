/*
 * Copyright (c) 2026 Kevin Su
 * SPDX-License-Identifier: Apache-2.0
 *
 * Tiny Tapeout Top-Level Wrapper for the Protocol Emulator ASIC
 */

`default_nettype none

module tt_um_proto_emu (
    input  wire [7:0] ui_in,    // Dedicated inputs  ([2:0]=Host SPI, [7:3]=Proto IN)
    output wire [7:0] uo_out,   // Dedicated outputs ([1:0]=Host MISO/IRQ, [7:2]=Proto OUT)
    input  wire [7:0] uio_in,   // IOs: Input path   (Proto BIDIR)
    output wire [7:0] uio_out,  // IOs: Output path  (Proto BIDIR)
    output wire [7:0] uio_oe,   // IOs: Enable path  (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // 60 MHz system clock
    input  wire       rst_n     // reset_n - low to reset
);

  proto_emu_top u_top (
      .clk    (clk),
      .rst_n  (rst_n),
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe)
  );

  wire _unused = &{ena, 1'b0};

endmodule
