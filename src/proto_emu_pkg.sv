// SPDX-License-Identifier: Apache-2.0
// Protocol Emulator ASIC - Shared Package (for SystemVerilog testbenches)
// Synthesizable modules include `proto_emu_defs.svh` directly for Yosys 0.55 compatibility.

`ifndef PROTO_EMU_PKG_SV
`define PROTO_EMU_PKG_SV

package proto_emu_pkg;
  localparam int NUM_PROTO_PINS = 19;
`include "proto_emu_defs.svh"
endpackage

`endif
