// SPDX-License-Identifier: Apache-2.0
// Protocol Emulator ASIC - Shared Package (constants, ISA, register map)

`ifndef PROTO_EMU_PKG_SV
`define PROTO_EMU_PKG_SV

package proto_emu_pkg;

  // ---------------------------------------------------------------------------
  // System Geometry
  // ---------------------------------------------------------------------------
  localparam int NUM_THREADS    = 4;
  localparam int NUM_REGS       = 8;     // R0 hardwired to 0, R1..R7 GPRs
  localparam int NUM_LANES      = 4;     // 60 MHz streaming PHY lanes
  localparam int FIFO_DEPTH     = 2;     // Per-thread TX and RX FIFO depth
  localparam int CALL_DEPTH     = 2;     // Per-thread hardware call stack depth
  localparam int NUM_PROTO_PINS = 19;    // 8 uio + 5 ui_in[7:3] + 6 uo_out[7:2]
  localparam int NUM_OUT_PINS   = 14;    // 8 uio + 6 uo_out[7:2]
  localparam int PROG_DEPTH     = 1024;  // Shared 1024x32 program/data SRAM
  localparam int TRACE_DEPTH    = 1024;  // 1024x16 RLE capture/replay SRAM

  // ---------------------------------------------------------------------------
  // Host SPI Commands
  // ---------------------------------------------------------------------------
  localparam logic [7:0] SPI_CMD_NOP        = 8'h00;
  localparam logic [7:0] SPI_CMD_WR_PROG    = 8'h01;
  localparam logic [7:0] SPI_CMD_RD_PROG    = 8'h02;
  localparam logic [7:0] SPI_CMD_WR_REG     = 8'h03;
  localparam logic [7:0] SPI_CMD_RD_REG     = 8'h04;
  localparam logic [7:0] SPI_CMD_WR_TRACE   = 8'h05;
  localparam logic [7:0] SPI_CMD_RD_TRACE   = 8'h06;
  localparam logic [7:0] SPI_CMD_PUSH_TX    = 8'h07;
  localparam logic [7:0] SPI_CMD_POP_RX     = 8'h08;
  localparam logic [7:0] SPI_CMD_SOFT_RST   = 8'h0F;

  // ---------------------------------------------------------------------------
  // Barrel Core ISA Opcodes: instr[31:28]
  // ---------------------------------------------------------------------------
  localparam logic [3:0] OP_SYS      = 4'h0; // NOP, HALT, IRQ, PIN_SET, PIN_GET, TS_RD, TID, PHY_STS, MITM_STS
  localparam logic [3:0] OP_ALU_RR   = 4'h1; // Rd = alu(Rs1, Rs2)
  localparam logic [3:0] OP_ALU_RI   = 4'h2; // Rd = alu(Rs1, imm16)
  localparam logic [3:0] OP_LUI      = 4'h3; // Rd = {imm16, 16'h0}
  localparam logic [3:0] OP_LDM      = 4'h4; // Rd = PROG_SRAM[Rs1 + imm10]
  localparam logic [3:0] OP_STM      = 4'h5; // PROG_SRAM[Rs1 + imm10] = Rs2
  localparam logic [3:0] OP_BRANCH   = 4'h6; // JMP/BR/CALL/RET
  localparam logic [3:0] OP_WAIT_PIN = 4'h7; // WAIT_PIN_EDGE / LEVEL
  localparam logic [3:0] OP_WAIT_TS  = 4'h8; // WAIT_TIMESTAMP
  localparam logic [3:0] OP_WAIT_FIFO= 4'h9; // WAIT_FIFO
  localparam logic [3:0] OP_WAIT_PHY = 4'hA; // WAIT_PHY_EVENT
  localparam logic [3:0] OP_PHY_CMD  = 4'hB; // Trigger PHY shift/turnaround command
  localparam logic [3:0] OP_PHY_CFG  = 4'hC; // Write PHY config reg from Rs1
  localparam logic [3:0] OP_FIFO_PUSH= 4'hD; // Push Rs1 to thread TX FIFO / PHY TX data
  localparam logic [3:0] OP_FIFO_POP = 4'hE; // Pop thread RX FIFO / PHY RX data to Rd
  localparam logic [3:0] OP_TRACE    = 4'hF; // Read/write MitM or Trace marker

  // SYS sub-operations: instr[27:24]
  localparam logic [3:0] SYS_NOP      = 4'h0;
  localparam logic [3:0] SYS_HALT     = 4'h1;
  localparam logic [3:0] SYS_IRQ      = 4'h2;
  localparam logic [3:0] SYS_PIN_SET  = 4'h3; // direct drive bit/oe on thread's pin_out/pin_oe
  localparam logic [3:0] SYS_PIN_GET  = 4'h4; // read proto_in[Rs1/imm] into Rd
  localparam logic [3:0] SYS_TS_RD    = 4'h5; // read 60 MHz timestamp counter into Rd
  localparam logic [3:0] SYS_TID      = 4'h6; // read thread id into Rd
  localparam logic [3:0] SYS_PHY_STS  = 4'h7; // read PHY lane status into Rd
  localparam logic [3:0] SYS_MITM_STS = 4'h8; // read MitM status into Rd
  localparam logic [3:0] SYS_CLR_EVT  = 4'h9; // clear sticky event flags

  // ALU operations: instr[27:24]
  localparam logic [3:0] ALU_ADD    = 4'h0;
  localparam logic [3:0] ALU_SUB    = 4'h1;
  localparam logic [3:0] ALU_AND    = 4'h2;
  localparam logic [3:0] ALU_OR     = 4'h3;
  localparam logic [3:0] ALU_XOR    = 4'h4;
  localparam logic [3:0] ALU_SHL    = 4'h5;
  localparam logic [3:0] ALU_SHR    = 4'h6;
  localparam logic [3:0] ALU_SAR    = 4'h7;
  localparam logic [3:0] ALU_ROL    = 4'h8;
  localparam logic [3:0] ALU_ROR    = 4'h9;
  localparam logic [3:0] ALU_BITREV = 4'hA;
  localparam logic [3:0] ALU_PARITY = 4'hB;
  localparam logic [3:0] ALU_CMP    = 4'hC;
  localparam logic [3:0] ALU_NOT    = 4'hD;
  localparam logic [3:0] ALU_MOV    = 4'hE;
  localparam logic [3:0] ALU_POPCNT = 4'hF;

  // Branch conditions: instr[27:24]
  localparam logic [3:0] BR_ALW    = 4'h0;
  localparam logic [3:0] BR_Z      = 4'h1;
  localparam logic [3:0] BR_NZ     = 4'h2;
  localparam logic [3:0] BR_C      = 4'h3;
  localparam logic [3:0] BR_NC     = 4'h4;
  localparam logic [3:0] BR_N      = 4'h5;
  localparam logic [3:0] BR_NN     = 4'h6;
  localparam logic [3:0] BR_PIN_HI = 4'h7;
  localparam logic [3:0] BR_PIN_LO = 4'h8;
  localparam logic [3:0] BR_CALL   = 4'hE;
  localparam logic [3:0] BR_RET    = 4'hF;

  // WAIT_PIN modes
  localparam logic [1:0] EDGE_LEVEL = 2'b00;
  localparam logic [1:0] EDGE_RISE  = 2'b01;
  localparam logic [1:0] EDGE_FALL  = 2'b10;
  localparam logic [1:0] EDGE_BOTH  = 2'b11;

  // PHY event mask bits (shared by WAIT_PHY_EVENT and sticky event flags)
  localparam int EVT_SHIFT_DONE = 0;
  localparam int EVT_RX_READY   = 1;
  localparam int EVT_CRC_ZERO   = 2;
  localparam int EVT_ARB_LOST   = 3;
  localparam int EVT_STUFF_ERR  = 4;
  localparam int EVT_DPLL_LOCK  = 5;
  localparam int EVT_SE0_DET    = 6;
  localparam int EVT_MITM_TRIG  = 7;

  // PHY Line Coding Modes
  localparam logic [1:0] LINE_NRZ   = 2'b00;
  localparam logic [1:0] LINE_NRZI  = 2'b01;
  localparam logic [1:0] LINE_MANCH = 2'b10;
  localparam logic [1:0] LINE_DIFF  = 2'b11;

  // PHY Post-Shift OE Actions
  localparam logic [1:0] OE_KEEP       = 2'b00;
  localparam logic [1:0] OE_HIZ_DELAY  = 2'b01;
  localparam logic [1:0] OE_SWITCH_RX  = 2'b10;
  localparam logic [1:0] OE_OPEN_DRAIN = 2'b11;

  // MitM Actions
  localparam logic [2:0] MITM_ACT_TRIG_ONLY = 3'd0;
  localparam logic [2:0] MITM_ACT_BIT_FLIP  = 3'd1;
  localparam logic [2:0] MITM_ACT_FORCE_0   = 3'd2;
  localparam logic [2:0] MITM_ACT_FORCE_1   = 3'd3;
  localparam logic [2:0] MITM_ACT_GLITCH    = 3'd4;
  localparam logic [2:0] MITM_ACT_SUB_DATA  = 3'd5;

  // ---------------------------------------------------------------------------
  // Register Map (10-bit word addresses)
  // ---------------------------------------------------------------------------
  localparam logic [9:0] REG_SYS_CTRL        = 10'h000;
  localparam logic [9:0] REG_SYS_STATUS      = 10'h001;
  localparam logic [9:0] REG_IRQ_ENABLE      = 10'h002;
  localparam logic [9:0] REG_IRQ_STATUS      = 10'h003;
  localparam logic [9:0] REG_TS_LO           = 10'h004;
  localparam logic [9:0] REG_IRQ_CODE        = 10'h005;

  localparam logic [9:0] REG_THREAD_PC_BASE  = 10'h010; // 0x010..0x013
  localparam logic [9:0] REG_THREAD_STS_BASE = 10'h014; // 0x014..0x017
  localparam logic [9:0] REG_THREAD_FLV_BASE = 10'h018; // 0x018..0x01B
  localparam logic [9:0] REG_THREAD_EVT_BASE = 10'h01C; // 0x01C..0x01F

  localparam logic [9:0] REG_PHY_BASE        = 10'h040; // 0x040..0x07F (4 lanes x 0x10)
  localparam logic [3:0] PHY_OFF_CFG0        = 4'h0;
  localparam logic [3:0] PHY_OFF_DPLL_IM     = 4'h1;
  localparam logic [3:0] PHY_OFF_DPLL_PH     = 4'h2;
  localparam logic [3:0] PHY_OFF_CRC_POLY    = 4'h3;
  localparam logic [3:0] PHY_OFF_CRC_INIT    = 4'h4;
  localparam logic [3:0] PHY_OFF_CRC_XOROUT  = 4'h5;
  localparam logic [3:0] PHY_OFF_CRC_STATE   = 4'h6;
  localparam logic [3:0] PHY_OFF_TX_DATA     = 4'h7;
  localparam logic [3:0] PHY_OFF_RX_DATA     = 4'h8;
  localparam logic [3:0] PHY_OFF_CMD         = 4'h9;
  localparam logic [3:0] PHY_OFF_STATUS      = 4'hA;

  localparam logic [9:0] REG_MITM_CTRL       = 10'h080;
  localparam logic [9:0] REG_MITM_LEN_DELAY  = 10'h081;
  localparam logic [9:0] REG_MITM_PATTERN    = 10'h082;
  localparam logic [9:0] REG_MITM_MASK       = 10'h083;
  localparam logic [9:0] REG_MITM_SUB_DATA   = 10'h084;
  localparam logic [9:0] REG_MITM_STATUS     = 10'h085;

  localparam logic [9:0] REG_TRACE_CTRL      = 10'h090;
  localparam logic [9:0] REG_TRACE_RANGE     = 10'h091;
  localparam logic [9:0] REG_TRACE_STATUS    = 10'h092;
  localparam logic [9:0] REG_TRACE_ENTRY_CNT = 10'h093;
  localparam logic [9:0] REG_TRACE_PIN_MAP   = 10'h094;

  localparam logic [9:0] REG_XBAR_UIO_BASE   = 10'h0A0; // 0x0A0..0x0A7
  localparam logic [9:0] REG_XBAR_UO_BASE    = 10'h0A8; // 0x0A8..0x0AD
  localparam logic [9:0] REG_XBAR_PHY_RX_BASE= 10'h0B0; // 0x0B0..0x0B3

endpackage

`endif
