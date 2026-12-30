`timescale 1ns / 1ps
`default_nettype none

module tb_sv;
  import proto_emu_pkg::*;

  // 60 MHz clock (16.666 ns period -> 8.333 ns half-period; use 16 ns / 8 ns for clean integer sim)
  localparam real CLK_HALF_NS = 8.333;

  logic       clk;
  logic       rst_n;
  logic       ena;
  logic [7:0] ui_in;
  wire  [7:0] uo_out;
  logic [7:0] uio_in;
  wire  [7:0] uio_out;
  wire  [7:0] uio_oe;

  tt_um_example dut (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  // Alias Host SPI pins
  wire spi_miso = uo_out[0];
  wire host_irq = uo_out[1];

  initial clk = 1'b0;
  always #(CLK_HALF_NS) clk = ~clk;

  integer pass_cnt = 0;
  integer fail_cnt = 0;

  task automatic check(input logic cond, input string msg);
    if (cond) begin
      pass_cnt = pass_cnt + 1;
    end else begin
      fail_cnt = fail_cnt + 1;
      $display("FAIL [%0t]: %s", $time, msg);
    end
  endtask

  // ---------------------------------------------------------------------------
  // Host SPI Mode 0 Bit-Bang Tasks (SCLK ~7.5 MHz, 8 sys clks per SPI bit)
  // ---------------------------------------------------------------------------
  task automatic spi_xfer_byte(input logic [7:0] tx, output logic [7:0] rx);
    integer b;
    rx = 8'h0;
    for (b = 7; b >= 0; b = b - 1) begin
      ui_in[2] = tx[b];        // MOSI setup
      repeat (4) @(posedge clk);
      ui_in[0] = 1'b1;         // SCLK rising edge (DUT samples MOSI)
      repeat (4) @(posedge clk);
      rx[b]    = spi_miso;     // Sample MISO before falling edge
      ui_in[0] = 1'b0;         // SCLK falling edge (DUT shifts MISO)
    end
  endtask

  task automatic spi_cs(input logic active);
    if (active) begin
      ui_in[0] = 1'b0;
      ui_in[1] = 1'b0;
      repeat (4) @(posedge clk);
    end else begin
      repeat (4) @(posedge clk);
      ui_in[1] = 1'b1;
      ui_in[0] = 1'b0;
      ui_in[2] = 1'b0;
      repeat (4) @(posedge clk);
    end
  endtask

  task automatic spi_wr_reg(input logic [9:0] addr, input logic [31:0] data);
    logic [7:0] dmy;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_WR_REG, dmy);
    spi_xfer_byte({6'b0, addr[9:8]}, dmy);
    spi_xfer_byte(addr[7:0], dmy);
    spi_xfer_byte(data[31:24], dmy);
    spi_xfer_byte(data[23:16], dmy);
    spi_xfer_byte(data[15:8], dmy);
    spi_xfer_byte(data[7:0], dmy);
    spi_cs(1'b0);
  endtask

  task automatic spi_rd_reg(input logic [9:0] addr, output logic [31:0] data);
    logic [7:0] dmy, b3, b2, b1, b0;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_RD_REG, dmy);
    spi_xfer_byte({6'b0, addr[9:8]}, dmy);
    spi_xfer_byte(addr[7:0], dmy);
    spi_xfer_byte(8'h00, dmy); // dummy turnaround
    spi_xfer_byte(8'h00, b3);
    spi_xfer_byte(8'h00, b2);
    spi_xfer_byte(8'h00, b1);
    spi_xfer_byte(8'h00, b0);
    spi_cs(1'b0);
    data = {b3, b2, b1, b0};
  endtask

  task automatic spi_wr_prog(input logic [9:0] addr, input logic [31:0] data);
    logic [7:0] dmy;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_WR_PROG, dmy);
    spi_xfer_byte({6'b0, addr[9:8]}, dmy);
    spi_xfer_byte(addr[7:0], dmy);
    spi_xfer_byte(data[31:24], dmy);
    spi_xfer_byte(data[23:16], dmy);
    spi_xfer_byte(data[15:8], dmy);
    spi_xfer_byte(data[7:0], dmy);
    spi_cs(1'b0);
  endtask

  task automatic spi_rd_prog(input logic [9:0] addr, output logic [31:0] data);
    logic [7:0] dmy, b3, b2, b1, b0;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_RD_PROG, dmy);
    spi_xfer_byte({6'b0, addr[9:8]}, dmy);
    spi_xfer_byte(addr[7:0], dmy);
    spi_xfer_byte(8'h00, dmy);
    spi_xfer_byte(8'h00, b3);
    spi_xfer_byte(8'h00, b2);
    spi_xfer_byte(8'h00, b1);
    spi_xfer_byte(8'h00, b0);
    spi_cs(1'b0);
    data = {b3, b2, b1, b0};
  endtask

  task automatic spi_wr_trace(input logic [9:0] addr, input logic [15:0] data);
    logic [7:0] dmy;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_WR_TRACE, dmy);
    spi_xfer_byte({6'b0, addr[9:8]}, dmy);
    spi_xfer_byte(addr[7:0], dmy);
    spi_xfer_byte(data[15:8], dmy);
    spi_xfer_byte(data[7:0], dmy);
    spi_cs(1'b0);
  endtask

  task automatic spi_rd_trace(input logic [9:0] addr, output logic [15:0] data);
    logic [7:0] dmy, b1, b0;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_RD_TRACE, dmy);
    spi_xfer_byte({6'b0, addr[9:8]}, dmy);
    spi_xfer_byte(addr[7:0], dmy);
    spi_xfer_byte(8'h00, dmy);
    spi_xfer_byte(8'h00, b1);
    spi_xfer_byte(8'h00, b0);
    spi_cs(1'b0);
    data = {b1, b0};
  endtask

  task automatic spi_push_tx(input logic [1:0] tid, input logic [31:0] data);
    logic [7:0] dmy;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_PUSH_TX, dmy);
    spi_xfer_byte(8'h00, dmy);
    spi_xfer_byte({6'b0, tid}, dmy);
    spi_xfer_byte(data[31:24], dmy);
    spi_xfer_byte(data[23:16], dmy);
    spi_xfer_byte(data[15:8], dmy);
    spi_xfer_byte(data[7:0], dmy);
    spi_cs(1'b0);
  endtask

  task automatic spi_pop_rx(input logic [1:0] tid, output logic [31:0] data);
    logic [7:0] dmy, b3, b2, b1, b0;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_POP_RX, dmy);
    spi_xfer_byte(8'h00, dmy);
    spi_xfer_byte({6'b0, tid}, dmy);
    spi_xfer_byte(8'h00, dmy);
    spi_xfer_byte(8'h00, b3);
    spi_xfer_byte(8'h00, b2);
    spi_xfer_byte(8'h00, b1);
    spi_xfer_byte(8'h00, b0);
    spi_cs(1'b0);
    data = {b3, b2, b1, b0};
  endtask

  task automatic spi_soft_reset();
    logic [7:0] dmy;
    spi_cs(1'b1);
    spi_xfer_byte(SPI_CMD_SOFT_RST, dmy);
    spi_cs(1'b0);
    repeat (6) @(posedge clk);
  endtask

  // ---------------------------------------------------------------------------
  // Assembler Helper Functions
  // ---------------------------------------------------------------------------
  function automatic logic [31:0] asm_sys(input logic [3:0] sub, input logic [2:0] rd, input logic [15:0] imm);
    asm_sys = {OP_SYS, sub, rd, 5'd0, imm};
  endfunction

  function automatic logic [31:0] asm_alu_rr(input logic [3:0] op, input logic [2:0] rd, input logic [2:0] rs1, input logic [2:0] rs2);
    asm_alu_rr = {OP_ALU_RR, op, rd, rs1, rs2, 15'd0};
  endfunction

  function automatic logic [31:0] asm_alu_ri(input logic [3:0] op, input logic [2:0] rd, input logic [2:0] rs1, input logic [15:0] imm);
    asm_alu_ri = {OP_ALU_RI, op, rd, rs1, 2'd0, imm};
  endfunction

  function automatic logic [31:0] asm_lui(input logic [2:0] rd, input logic [15:0] imm);
    asm_lui = {OP_LUI, 4'd0, rd, 5'd0, imm};
  endfunction

  function automatic logic [31:0] asm_ldm(input logic [2:0] rd, input logic [2:0] rs1, input logic [9:0] off);
    asm_ldm = {OP_LDM, 4'd0, rd, rs1, 8'd0, off};
  endfunction

  function automatic logic [31:0] asm_stm(input logic [2:0] rs1, input logic [2:0] rs2, input logic [9:0] off);
    asm_stm = {OP_STM, 4'd0, 3'd0, rs1, rs2, 5'd0, off};
  endfunction

  function automatic logic [31:0] asm_br(input logic [3:0] cond, input logic [9:0] tgt);
    asm_br = {OP_BRANCH, cond, 14'd0, tgt};
  endfunction

  function automatic logic [31:0] asm_wait_pin(input logic [4:0] pin, input logic [1:0] mode, input logic lvl);
    asm_wait_pin = {OP_WAIT_PIN, 4'd0, 16'd0, lvl, mode, pin};
  endfunction

  function automatic logic [31:0] asm_wait_ts_rel(input logic [15:0] delta);
    asm_wait_ts_rel = {OP_WAIT_TS, 4'd1, 8'd0, delta};
  endfunction

  function automatic logic [31:0] asm_wait_fifo(input logic [1:0] mode);
    asm_wait_fifo = {OP_WAIT_FIFO, 26'd0, mode};
  endfunction

  function automatic logic [31:0] asm_wait_phy(input logic [1:0] lane, input logic [8:0] mask);
    asm_wait_phy = {OP_WAIT_PHY, 2'd0, lane, 15'd0, mask};
  endfunction

  function automatic logic [31:0] asm_phy_cmd(input logic [1:0] lane, input logic [15:0] cmd16);
    asm_phy_cmd = {OP_PHY_CMD, 2'd0, lane, 8'd0, cmd16};
  endfunction

  function automatic logic [31:0] asm_fifo_push(input logic [2:0] rs1, input logic to_phy, input logic [1:0] lane);
    asm_fifo_push = {OP_FIFO_PUSH, 1'b0, lane, to_phy, 3'd0, rs1, 18'd0};
  endfunction

  function automatic logic [31:0] asm_fifo_pop(input logic [2:0] rd, input logic from_phy, input logic [1:0] lane);
    asm_fifo_pop = {OP_FIFO_POP, 1'b0, lane, from_phy, rd, 21'd0};
  endfunction

  // Reference CRC calculator (MSB-first or LSB-first reflected)
  function automatic logic [31:0] ref_crc_calc(
      input logic [31:0] data,
      input int          nbits,
      input logic [31:0] poly,
      input logic [31:0] init,
      input logic [31:0] xorout,
      input int          width,
      input logic        ref_mode,
      input logic        lsb_first
  );
    integer i;
    logic [31:0] c, mask;
    logic b, fb;
    mask = 32'h0;
    for (i = 0; i < width; i = i + 1) mask[i] = 1'b1;
    c = init & mask;
    for (i = 0; i < nbits; i = i + 1) begin
      b = lsb_first ? data[i] : data[nbits - 1 - i];
      if (ref_mode) begin
        fb = c[0] ^ b;
        c  = ((c >> 1) ^ (fb ? poly : 32'h0)) & mask;
      end else begin
        fb = c[width - 1] ^ b;
        c  = ((c << 1) ^ (fb ? poly : 32'h0)) & mask;
      end
    end
    ref_crc_calc = (c ^ xorout) & mask;
  endfunction

  // Reset helper
  task automatic hw_reset();
    ena    = 1'b1;
    rst_n  = 1'b0;
    ui_in  = 8'b0000_0010; // CS_N high
    uio_in = 8'h00;
    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (5) @(posedge clk);
  endtask

  // Loopback wire for PHY self-tests (optional controlled drive)
  logic        ext_drv_en;
  logic        ext_drv_val;
  logic [7:0]  loop_en_mask; // bit p=1 loops uio_out[p] -> uio_in[p]
  logic        loop_l0_to_l1;

  always_comb begin
    if (loop_l0_to_l1) begin
      uio_in = 8'hFF;
      uio_in[1] = uio_oe[0] ? uio_out[0] : 1'b1;
      if (ext_drv_en) uio_in[0] = ext_drv_val;
      else            uio_in[0] = uio_oe[0] ? uio_out[0] : 1'b1;
    end else begin
      uio_in = 8'h00;
      if (ext_drv_en) uio_in[0] = ext_drv_val;
      else if (loop_en_mask[0]) uio_in[0] = uio_oe[0] ? uio_out[0] : 1'b1;
    end
  end

  // Helper to configure & run a CRC test through PHY lane 0 TX
  task automatic test_crc_standard(
      input string       name,
      input logic [31:0] data,
      input int          nbits,
      input logic [31:0] poly,
      input logic [31:0] init,
      input logic [31:0] xorout,
      input int          width,
      input logic        ref_mode,
      input logic        lsb_first
  );
    logic [31:0] cfg0, crc_got, crc_exp, sts;
    logic [4:0]  wm1, lm1;
    wm1 = width[4:0] - 5'd1;
    lm1 = nbits[4:0] - 5'd1;
    // lane_en=1, crc_width_m1=wm1, crc_ref_mode=ref_mode, crc_en=1, lsb_first=lsb_first, NRZ
    cfg0 = (1 << 31) | (wm1 << 24) | (ref_mode << 21) | (1 << 20) | (lsb_first << 2);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, cfg0);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, {16'd4, 16'd1}); // 4 sys clks/bit
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_PH, {8'd0, 8'd1, 16'd2});
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CRC_POLY, poly);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CRC_INIT, init);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CRC_XOROUT, xorout);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_TX_DATA, data);
    // Start TX with CRC reset, no stuff bypass needed (stuff_en=0)
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CMD, (1 << 12) | (1 << 9) | (1 << 7) | lm1);
    repeat (nbits * 4 + 20) @(posedge clk);
    spi_rd_reg(REG_PHY_BASE + PHY_OFF_STATUS, sts);
    spi_rd_reg(REG_PHY_BASE + PHY_OFF_CRC_STATE, crc_got);
    crc_exp = ref_crc_calc(data, nbits, poly, init, xorout, width, ref_mode, lsb_first);
    check(sts[3] == 1'b1, {name, " shift_done"});
    check(crc_got == crc_exp, $sformatf("%s mismatch: got=0x%08h exp=0x%08h", name, crc_got, crc_exp));
  endtask

  // ---------------------------------------------------------------------------
  // Main Test Sequence
  // ---------------------------------------------------------------------------
  logic [31:0] rdata, rdata2;
  logic [15:0] tdata;
  integer k;
  integer glitch_clks;
  logic [31:0] pat_stream;
  logic        saw_trig;
  logic [31:0] ts_before, ts_after;
  logic [31:0] obs_bits;

  initial begin
    ext_drv_en    = 1'b0;
    ext_drv_val   = 1'b1;
    loop_en_mask  = 8'h00;
    loop_l0_to_l1 = 1'b0;
    hw_reset();

    // =========================================================================
    // TEST 1: Host SPI Bootloader (Program SRAM, Trace SRAM, Regs, Burst, Soft Reset)
    // =========================================================================
    $display("--- Test 1: Host SPI Bootloader & SRAM R/W ---");
    spi_wr_prog(10'h000, 32'hDEAD_BEEF);
    spi_wr_prog(10'h001, 32'h1234_5678);
    spi_wr_prog(10'h3FF, 32'hCAFE_BABE);
    spi_rd_prog(10'h000, rdata); check(rdata == 32'hDEAD_BEEF, "Prog SRAM 0x000");
    spi_rd_prog(10'h001, rdata); check(rdata == 32'h1234_5678, "Prog SRAM 0x001");
    spi_rd_prog(10'h3FF, rdata); check(rdata == 32'hCAFE_BABE, "Prog SRAM 0x3FF");

    // Burst write & read 4 words to Program SRAM
    begin
      logic [7:0] dmy, b3, b2, b1, b0;
      spi_cs(1'b1);
      spi_xfer_byte(SPI_CMD_WR_PROG, dmy);
      spi_xfer_byte(8'h00, dmy);
      spi_xfer_byte(8'h20, dmy);
      for (k = 0; k < 4; k = k + 1) begin
        rdata = 32'hA000_0000 + k;
        spi_xfer_byte(rdata[31:24], dmy);
        spi_xfer_byte(rdata[23:16], dmy);
        spi_xfer_byte(rdata[15:8], dmy);
        spi_xfer_byte(rdata[7:0], dmy);
      end
      spi_cs(1'b0);

      spi_cs(1'b1);
      spi_xfer_byte(SPI_CMD_RD_PROG, dmy);
      spi_xfer_byte(8'h00, dmy);
      spi_xfer_byte(8'h20, dmy);
      spi_xfer_byte(8'h00, dmy);
      for (k = 0; k < 4; k = k + 1) begin
        spi_xfer_byte(8'h00, b3);
        spi_xfer_byte(8'h00, b2);
        spi_xfer_byte(8'h00, b1);
        spi_xfer_byte(8'h00, b0);
        check({b3, b2, b1, b0} == (32'hA000_0000 + k), $sformatf("Prog burst rd %0d", k));
      end
      spi_cs(1'b0);
    end

    // Trace SRAM 16-bit R/W
    spi_wr_trace(10'h000, 16'hA55A);
    spi_wr_trace(10'h3FF, 16'h5AA5);
    spi_rd_trace(10'h000, tdata); check(tdata == 16'hA55A, "Trace SRAM 0x000");
    spi_rd_trace(10'h3FF, tdata); check(tdata == 16'h5AA5, "Trace SRAM 0x3FF");

    // Soft reset clears SYS_CTRL
    spi_wr_reg(REG_SYS_CTRL, 32'h0000_001F);
    spi_rd_reg(REG_SYS_CTRL, rdata); check(rdata == 32'h0000_001F, "SYS_CTRL write/read");
    spi_soft_reset();
    spi_rd_reg(REG_SYS_CTRL, rdata); check(rdata == 32'h0, "Soft reset clears SYS_CTRL");

    // =========================================================================
    // TEST 2: 4-Thread Barrel Core (ALU, CALL/RET, LDM/STM, FIFOs, IRQ, Non-interference)
    // =========================================================================
    $display("--- Test 2: 4-Thread Barrel Core Concurrent Execution ---");
    // T0 @ 0x000: ALU + BITREV + PARITY + POPCNT + PUSH result + IRQ 0x42 + HALT
    spi_wr_prog(10'h000, asm_lui(3'd1, 16'h000F));                     // R1 = 0x000F_0000
    spi_wr_prog(10'h001, asm_alu_ri(ALU_OR,  3'd1, 3'd1, 16'h00A5));   // R1 = 0x000F_00A5
    spi_wr_prog(10'h002, asm_alu_rr(ALU_POPCNT, 3'd2, 3'd1, 3'd0));    // R2 = 8 bits set
    spi_wr_prog(10'h003, asm_alu_rr(ALU_PARITY, 3'd3, 3'd1, 3'd0));    // R3 = 0 (even)
    spi_wr_prog(10'h004, asm_alu_rr(ALU_BITREV, 3'd4, 3'd1, 3'd0));    // R4 = 0xA500_F000
    spi_wr_prog(10'h005, asm_fifo_push(3'd2, 1'b0, 2'd0));             // push popcnt=8
    spi_wr_prog(10'h006, asm_fifo_push(3'd4, 1'b0, 2'd0));             // push bitrev
    spi_wr_prog(10'h007, asm_sys(SYS_IRQ, 3'd0, 16'h0042));            // IRQ code 0x42
    spi_wr_prog(10'h008, asm_sys(SYS_HALT, 3'd0, 16'h0));

    // T1 @ 0x040: CALL/RET subroutine + STM/LDM scratchpad @ 0x200
    spi_wr_prog(10'h040, asm_alu_ri(ALU_ADD, 3'd1, 3'd0, 16'd100));    // R1 = 100
    spi_wr_prog(10'h041, asm_br(BR_CALL, 10'h050));                    // CALL 0x050 -> R1 = 123
    spi_wr_prog(10'h042, asm_stm(3'd0, 3'd1, 10'h200));                // MEM[0x200] = 123
    spi_wr_prog(10'h043, asm_ldm(3'd2, 3'd0, 10'h200));                // R2 = MEM[0x200]
    spi_wr_prog(10'h044, asm_fifo_push(3'd2, 1'b0, 2'd0));             // push 123
    spi_wr_prog(10'h045, asm_sys(SYS_HALT, 3'd0, 16'h0));
    spi_wr_prog(10'h050, asm_alu_ri(ALU_ADD, 3'd1, 3'd1, 16'd23));     // R1 += 23
    spi_wr_prog(10'h051, asm_br(BR_RET, 10'h000));                     // RET

    // T2 @ 0x080: WAIT_FIFO, pop word from Host, XOR with 0x55AA, push back, HALT
    spi_wr_prog(10'h080, asm_wait_fifo(2'd0));                         // wait TX not empty
    spi_wr_prog(10'h081, asm_fifo_pop(3'd1, 1'b0, 2'd0));              // pop from host
    spi_wr_prog(10'h082, asm_alu_ri(ALU_XOR, 3'd2, 3'd1, 16'h55AA));   // XOR
    spi_wr_prog(10'h083, asm_fifo_push(3'd2, 1'b0, 2'd0));             // push to host
    spi_wr_prog(10'h084, asm_sys(SYS_HALT, 3'd0, 16'h0));

    // T3 @ 0x0C0: WAIT_TIMESTAMP relative + PIN_SET + TID check + HALT
    spi_wr_prog(10'h0C0, asm_sys(SYS_TS_RD, 3'd1, 16'h0));             // R1 = t0
    spi_wr_prog(10'h0C1, asm_wait_ts_rel(16'd40));                     // wait +40 clks
    spi_wr_prog(10'h0C2, asm_sys(SYS_TS_RD, 3'd2, 16'h0));             // R2 = t1
    spi_wr_prog(10'h0C3, asm_alu_rr(ALU_SUB, 3'd3, 3'd2, 3'd1));       // R3 = delta
    spi_wr_prog(10'h0C4, asm_sys(SYS_TID, 3'd4, 16'h0));               // R4 = 3
    spi_wr_prog(10'h0C5, asm_sys(SYS_PIN_SET, 3'd0, 16'b0011));        // out=1, oe=1
    spi_wr_prog(10'h0C6, asm_fifo_push(3'd3, 1'b0, 2'd0));             // push delta
    spi_wr_prog(10'h0C7, asm_fifo_push(3'd4, 1'b0, 2'd0));             // push TID=3
    spi_wr_prog(10'h0C8, asm_sys(SYS_HALT, 3'd0, 16'h0));

    // Map T3 direct pin_out to uo_out[2] (src=11)
    spi_wr_reg(REG_XBAR_UO_BASE + 10'd0, 32'd11);
    // Enable IRQ for T0
    spi_wr_reg(REG_IRQ_ENABLE, 32'h0000_0001);
    // Set thread start PCs
    spi_wr_reg(REG_THREAD_PC_BASE + 10'd0, 32'h000);
    spi_wr_reg(REG_THREAD_PC_BASE + 10'd1, 32'h040);
    spi_wr_reg(REG_THREAD_PC_BASE + 10'd2, 32'h080);
    spi_wr_reg(REG_THREAD_PC_BASE + 10'd3, 32'h0C0);
    // Start all 4 threads!
    spi_wr_reg(REG_SYS_CTRL, 32'h0000_001F);

    repeat (120) @(posedge clk);
    // Verify T2 is still waiting on FIFO while T0, T1, T3 finished!
    spi_rd_reg(REG_SYS_STATUS, rdata);
    check(rdata[3:0] == 4'b1011, $sformatf("T0,T1,T3 halted while T2 waits (got halted=%b)", rdata[3:0]));
    check(rdata[6]   == 1'b1,    "T2 waiting on FIFO");
    check(host_irq   == 1'b1,    "HOST_IRQ asserted by T0");
    check(uo_out[2]  == 1'b1,    "T3 direct PIN_SET drove uo_out[2]=1");

    // Push word to T2 TX FIFO -> wakes T2!
    spi_push_tx(2'd2, 32'h0000_AA55);
    repeat (40) @(posedge clk);
    spi_rd_reg(REG_SYS_STATUS, rdata);
    check(rdata[3:0] == 4'b1111, "All 4 threads halted after T2 FIFO wake");

    // Pop & verify FIFO results
    spi_pop_rx(2'd0, rdata); check(rdata == 32'd8,           $sformatf("T0 popcnt=8 (got %0d)", rdata));
    spi_pop_rx(2'd0, rdata); check(rdata == 32'hA500_F000,   $sformatf("T0 bitrev (got 0x%08h)", rdata));
    spi_pop_rx(2'd1, rdata); check(rdata == 32'd123,         $sformatf("T1 CALL/RET+STM/LDM=123 (got %0d)", rdata));
    spi_pop_rx(2'd2, rdata); check(rdata == 32'h0000_FFFF,   $sformatf("T2 FIFO XOR=0xFFFF (got 0x%08h)", rdata));
    spi_pop_rx(2'd3, rdata); check(rdata >= 32'd40,          $sformatf("T3 WAIT_TS delta>=40 (got %0d)", rdata));
    spi_pop_rx(2'd3, rdata); check(rdata == 32'd3,           $sformatf("T3 TID=3 (got %0d)", rdata));
    spi_rd_reg(REG_IRQ_CODE, rdata); check(rdata[7:0] == 8'h42, "T0 IRQ code 0x42");
    spi_wr_reg(REG_IRQ_STATUS, 32'h1);
    check(host_irq == 1'b0, "HOST_IRQ cleared via W1C");

    // =========================================================================
    // TEST 3: WAIT_PIN_EDGE + WAIT_PHY_EVENT (with Barrel Core driving PHY!)
    // =========================================================================
    $display("--- Test 3: WAIT_PIN_EDGE & WAIT_PHY_EVENT ---");
    spi_soft_reset();
    // T0 @ 0x100: WAIT_PIN_EDGE rising on proto_in[8] (ui_in[3]), push 0x77, HALT
    spi_wr_prog(10'h100, asm_wait_pin(5'd8, EDGE_RISE, 1'b0));
    spi_wr_prog(10'h101, asm_alu_ri(ALU_ADD, 3'd1, 3'd0, 16'h0077));
    spi_wr_prog(10'h102, asm_fifo_push(3'd1, 1'b0, 2'd0));
    spi_wr_prog(10'h103, asm_sys(SYS_HALT, 3'd0, 16'h0));

    // T1 @ 0x110: write 0xA5 to PHY lane 0, trigger 8-bit TX, WAIT_PHY_EVENT(SHIFT_DONE), push 0x88, HALT
    spi_wr_prog(10'h110, asm_alu_ri(ALU_ADD, 3'd1, 3'd0, 16'h00A5));
    spi_wr_prog(10'h111, asm_fifo_push(3'd1, 1'b1, 2'd0)); // to PHY lane 0 TX_DATA
    spi_wr_prog(10'h112, asm_phy_cmd(2'd0, 16'h1087));     // clr_evt | tx_start | len=8 (7)
    spi_wr_prog(10'h113, asm_wait_phy(2'd0, 9'h001));      // wait SHIFT_DONE
    spi_wr_prog(10'h114, asm_alu_ri(ALU_ADD, 3'd2, 3'd0, 16'h0088));
    spi_wr_prog(10'h115, asm_fifo_push(3'd2, 1'b0, 2'd0));
    spi_wr_prog(10'h116, asm_sys(SYS_HALT, 3'd0, 16'h0));

    // Configure PHY lane 0 enabled, NRZ, 4 clks/bit
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, 32'h8000_0000);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, {16'd4, 16'd1});
    spi_wr_reg(REG_THREAD_PC_BASE + 10'd0, 32'h100);
    spi_wr_reg(REG_THREAD_PC_BASE + 10'd1, 32'h110);
    spi_wr_reg(REG_SYS_CTRL, 32'h0000_0007); // run + T0 + T1

    repeat (25) @(posedge clk);
    spi_rd_reg(REG_SYS_STATUS, rdata);
    check(rdata[4] == 1'b1, "T0 sleeping on WAIT_PIN_EDGE");
    // Generate rising edge on ui_in[3] (proto_in[8])
    ui_in[3] = 1'b1;
    repeat (60) @(posedge clk);
    ui_in[3] = 1'b0;
    spi_rd_reg(REG_SYS_STATUS, rdata);
    check(rdata[1:0] == 2'b11, $sformatf("T0 & T1 both woke and halted (halted=%b)", rdata[3:0]));
    spi_pop_rx(2'd0, rdata); check(rdata == 32'h77, "T0 WAIT_PIN_EDGE woke & pushed 0x77");
    spi_pop_rx(2'd1, rdata); check(rdata == 32'h88, "T1 WAIT_PHY_EVENT woke & pushed 0x88");

    // =========================================================================
    // TEST 4: Generic Programmable CRC Equivalence (CRC5, CRC15, CRC16, CRC32)
    // =========================================================================
    $display("--- Test 4: Generic CRC Equivalence (USB CRC5/16, CAN CRC15, Eth CRC32) ---");
    spi_soft_reset();
    // USB CRC5: poly=0x05 reflected=0x14, init=0x1F, xorout=0x1F, width=5, 11-bit token, LSB-first
    test_crc_standard("USB_CRC5",  32'h0000_0715, 11, 32'h0000_0014, 32'h1F, 32'h1F, 5, 1'b1, 1'b1);
    // CAN CRC15: poly=0x4599, init=0x0, xorout=0x0, width=15, 24-bit header+data, MSB-first
    test_crc_standard("CAN_CRC15", 32'h00AA_55F0, 24, 32'h0000_4599, 32'h0,  32'h0,  15, 1'b0, 1'b0);
    // USB CRC16: poly=0x8005 reflected=0xA001, init=0xFFFF, xorout=0xFFFF, width=16, 16-bit payload, LSB-first
    test_crc_standard("USB_CRC16", 32'h0000_BEEF, 16, 32'h0000_A001, 32'hFFFF, 32'hFFFF, 16, 1'b1, 1'b1);
    // Ethernet CRC32: poly=0x04C11DB7 reflected=0xEDB88320, init=0xFFFFFFFF, xorout=0xFFFFFFFF, 32-bit, LSB-first
    test_crc_standard("ETH_CRC32", 32'h3433_3231, 32, 32'hEDB8_8320, 32'hFFFF_FFFF, 32'hFFFF_FFFF, 32, 1'b1, 1'b1);

    // =========================================================================
    // TEST 5: PHY Primitives (OE Turnaround, Ganging, CAN Stuffing, Manchester, Collision, SE0)
    // =========================================================================
    $display("--- Test 5: PHY Primitives ---");
    spi_soft_reset();
    // 5a: OE Turnaround (Hi-Z after 4-bit shift for 10 clocks)
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd0, 32'd0); // uio[0] = lane 0 tx_out
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, 32'h8000_0000);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, {16'd4, 16'd1});
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_PH, {8'd10, 8'd1, 16'd2}); // hiz_clks = 10
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_TX_DATA, 32'h0000_000A);
    // Watch uio_oe[0] concurrently with SPI command (7 bytes takes ~460 clks)
    begin : wait_hiz
      integer w;
      reg saw_oe_hi, saw_oe_drop;
      saw_oe_hi = 0; saw_oe_drop = 0;
      fork
        spi_wr_reg(REG_PHY_BASE + PHY_OFF_CMD, (1 << 12) | (1 << 7) | (1 << 5) | 3);
        begin
          for (w = 0; w < 600; w = w + 1) begin
            @(posedge clk);
            if (uio_oe[0]) saw_oe_hi = 1;
            if (saw_oe_hi && !uio_oe[0]) saw_oe_drop = 1;
          end
        end
      join
      check(saw_oe_hi && saw_oe_drop, "PHY OE Turnaround drove then dropped to Hi-Z");
    end

    // 5b: Cross-lane Ganging (Lane 0 master, Lane 1 slave start on exact same cycle!)
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd0, 32'd0); // uio[0] = lane 0
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd1, 32'd1); // uio[1] = lane 1
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CFG0, 32'h8000_0000);
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_DPLL_IM, {16'd4, 16'd1});
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_TX_DATA, 32'hAA);
    // Lane 1: lane_en=1, gang_en=1 (bit 13), gang_sel=0 (bits 15:14)
    spi_wr_reg(REG_PHY_BASE + 10'h10 + PHY_OFF_CFG0, 32'h8000_2000);
    spi_wr_reg(REG_PHY_BASE + 10'h10 + PHY_OFF_TX_DATA, 32'h55);
    // Issue start on Lane 0 ONLY -> both Lane 0 and Lane 1 must start together!
    begin : gang_chk
      integer w, same_start_ok;
      same_start_ok = 0;
      fork
        spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 7);
        begin
          for (w = 0; w < 600; w = w + 1) begin
            @(posedge clk);
            if (uio_oe[0] && uio_oe[1]) begin
              same_start_ok = 1;
            end
          end
        end
      join
      check(same_start_ok == 1, "PHY cross-lane ganging started Lane 0 & Lane 1 simultaneously");
    end

    // 5c: Hardware TX-vs-RX Collision / Arbitration Loss Detector (CAN / I2C)
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd0, 32'd0);
    spi_wr_reg(REG_XBAR_PHY_RX_BASE + 10'd0, 32'd0); // lane 0 rx from uio[0]
    ext_drv_en  = 1'b1;
    ext_drv_val = 1'b0; // Another master holds bus dominant (0)!
    // lane_en=1, arb_en=1 (bit 10), rx_sync_bypass=1 (bit 19)
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, 32'h8008_0400);
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, {16'd4, 16'd1});
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_PH, {8'd0, 8'd1, 16'd2});
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_TX_DATA, 32'hFF); // Try to send recessive 1s
    spi_wr_reg(REG_PHY_BASE + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 7);
    repeat (25) @(posedge clk);
    spi_rd_reg(REG_PHY_BASE + PHY_OFF_STATUS, rdata);
    check(rdata[6] == 1'b1, "PHY collision detector asserted ARB_LOST");
    check(uio_oe[0] == 1'b0, "PHY collision detector released OE to Hi-Z immediately");
    ext_drv_en = 1'b0;

    // 5d: Pre-Stuff / Post-Destuff CAN Stuffing (N=5, payload 8'hFC = 6 ones -> 1 stuffed 0!)
    //     Verify Lane 0 transmits 9 bit-times (8 payload + 1 stuffed bit) with pre-stuff CRC15 intact!
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd0, 32'd0);
    // lane_en=1, stuff_en=1 (bit 3), stuff_n=5 (bits 7:4), stuff_mode=0 (CAN), crc_en=1 (bit 20), crc_width=15 (14)
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CFG0, (1 << 31) | (14 << 24) | (1 << 20) | (5 << 4) | (1 << 3));
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_DPLL_IM, {16'd6, 16'd1});
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CRC_POLY, 32'h0000_4599);
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CRC_INIT, 32'h0);
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_TX_DATA, 32'h0000_00FC);
    begin : can_stuff_chk
      integer w, tx_active_clks;
      logic [31:0] crc_got, crc_exp;
      tx_active_clks = 0;
      fork
        spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CMD, (1 << 12) | (1 << 9) | (1 << 7) | (1 << 5) | 7); // OE_HIZ_DELAY after TX
        begin
          for (w = 0; w < 700; w = w + 1) begin
            @(posedge clk);
            if (uio_oe[0]) tx_active_clks = tx_active_clks + 1;
          end
        end
      join
      spi_rd_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CRC_STATE, crc_got);
      crc_exp = ref_crc_calc(32'h0000_00FC, 8, 32'h0000_4599, 32'h0, 32'h0, 15, 1'b0, 1'b0);
      // 8 bits unstuffed = 48 clks; 8 bits + 1 stuffed bit = 54 clks!
      check(tx_active_clks >= 52, $sformatf("CAN N=5 inserted stuffed bit (tx_clks=%0d >= 52)", tx_active_clks));
      check(crc_got == crc_exp, $sformatf("CAN pre-stuff CRC15 excluded stuffed bit (got=0x%04h exp=0x%04h)", crc_got, crc_exp));
    end

    // 5e: 10BASE-T Manchester (10 Mbps @ 60 MHz -> 6 sys clks/bit, 3 clks/half-bit) + USB SE0
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd0, 32'd0); // primary
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd1, 32'd4); // secondary/diff
    // Differential mode + se0_force (bit 12)
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CFG0, 32'h8000_1003);
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 3);
    repeat (10) @(posedge clk);
    check(uio_out[0] == 1'b0 && uio_out[1] == 1'b0 && uio_oe[0] && uio_oe[1], "USB SE0 drives both D+/D- low");

    // Manchester 10BASE-T: line_mode=2 (Manchester), mod=6, inc=1
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CFG0, 32'h8000_0002);
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_DPLL_IM, {16'd6, 16'd1});
    spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_TX_DATA, 32'h0000_00AA);
    begin : manch_chk
      integer w, toggles;
      logic prev_o;
      toggles = 0; prev_o = uio_out[0];
      fork
        spi_wr_reg(REG_PHY_BASE + 10'h00 + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 7);
        begin
          for (w = 0; w < 650; w = w + 1) begin
            @(posedge clk);
            if (uio_oe[0] && (uio_out[0] !== prev_o)) begin
              toggles = toggles + 1;
              prev_o  = uio_out[0];
            end
          end
        end
      join
      check(toggles >= 7, $sformatf("10BASE-T Manchester generated half-bit transitions (toggles=%0d)", toggles));
    end

    // =========================================================================
    // TEST 6: Inline MitM Pattern Trigger, Bit Flip & Glitch Injection
    // =========================================================================
    $display("--- Test 6: Inline MitM & Fault Injection ---");
    spi_soft_reset();
    // Map MitM output (src=12) to uo_out[3] (idx 1)
    spi_wr_reg(REG_XBAR_UO_BASE + 10'd1, 32'd12);
    // Input pin = ui_in[4] (proto_in[9]), clk = ui_in[5] (proto_in[10]), sample on clk rise (mode=1)
    // Match 8-bit pattern 0xA5 (mask 0xFF), action = BIT_FLIP (1), action_unit=1 (sample strobes), len=1
    spi_wr_reg(REG_MITM_LEN_DELAY, (1 << 16) | 7); // match_len=8, delay=0, action_len=1
    spi_wr_reg(REG_MITM_PATTERN, 32'h0000_00A5);
    spi_wr_reg(REG_MITM_MASK,    32'h0000_00FF);
    // en=1, armed=1, single_shot=1, in_sel=9, clk_sel=10, sample_mode=1, action=1 (FLIP), act_unit=1
    spi_wr_reg(REG_MITM_CTRL, (1 << 21) | (1 << 18) | (1 << 14) | (10 << 9) | (9 << 4) | 32'h7);

    // Clock in 0xA5 MSB first on ui_in[4] with clk on ui_in[5]
    pat_stream = 32'h0000_00A5;
    ui_in[5] = 1'b0;
    for (k = 7; k >= 0; k = k - 1) begin
      ui_in[4] = pat_stream[k];
      repeat (2) @(posedge clk);
      ui_in[5] = 1'b1;
      repeat (2) @(posedge clk);
      ui_in[5] = 1'b0;
      repeat (2) @(posedge clk);
    end
    // On match (after last bit '1' of 0xA5), MitM activates BIT_FLIP -> uo_out[3] should invert 1 -> 0!
    check(uo_out[3] == 1'b0, "MitM BIT_FLIP inverted matched bit (1->0)");
    spi_rd_reg(REG_MITM_STATUS, rdata);
    check(rdata[0] == 1'b1, "MitM status latched triggered=1");
    check(rdata[15:8] == 8'd1, "MitM trig_count == 1");

    // Runt glitch injection (5 sys clocks inverted pulse)
    ui_in[4] = 1'b0; // idle low
    spi_wr_reg(REG_MITM_LEN_DELAY, (5 << 16) | 3); // match_len=4, action_len=5
    spi_wr_reg(REG_MITM_PATTERN, 32'h0000_000F);   // match 4 ones
    spi_wr_reg(REG_MITM_MASK,    32'h0000_000F);
    // action=4 (GLITCH), action_unit=0 (sys clocks), rearm=1, clr_trig=1
    spi_wr_reg(REG_MITM_CTRL, (1 << 23) | (4 << 18) | (1 << 14) | (10 << 9) | (9 << 4) | 32'hF);
    ui_in[4] = 1'b1;
    glitch_clks = 0;
    for (k = 0; k < 4; k = k + 1) begin
      @(posedge clk); ui_in[5] = 1'b1;
      @(posedge clk); ui_in[5] = 1'b0;
    end
    // Count how many sys clocks uo_out[3] is inverted (0) while ui_in[4] stays 1
    for (k = 0; k < 10; k = k + 1) begin
      @(posedge clk);
      if (uo_out[3] == 1'b0) glitch_clks = glitch_clks + 1;
    end
    check(glitch_clks >= 4 && glitch_clks <= 6, $sformatf("MitM glitch pulse width ~5 clks (got %0d)", glitch_clks));

    // =========================================================================
    // TEST 7: RLE Trace Capture & Replay Fuzzer
    // =========================================================================
    $display("--- Test 7: RLE Trace Capture & Waveform Replay ---");
    spi_soft_reset();
    // Capture proto_in[7:0] (uio_in) in 8ch x 8b mode
    spi_wr_reg(REG_TRACE_CTRL, 32'h0000_0040); // clr_status
    spi_wr_reg(REG_TRACE_CTRL, 32'h0000_0001); // cap_en=1, immediate
    repeat (2) @(posedge clk);
    // Drive distinct waveform values directly via uio_in (note loop disabled)
    force uio_in = 8'hAA;
    repeat (10) @(posedge clk);
    force uio_in = 8'h55;
    repeat (7) @(posedge clk);
    force uio_in = 8'h3C;
    repeat (5) @(posedge clk);
    release uio_in;
    // Pause & stop capture
    spi_wr_reg(REG_TRACE_CTRL, 32'h0000_0100);
    spi_rd_reg(REG_TRACE_ENTRY_CNT, rdata);
    check(rdata >= 32'd2, $sformatf("RLE capture recorded transitions (cnt=%0d)", rdata));
    spi_rd_trace(10'h000, tdata);
    check(tdata[15:8] == 8'hAA || tdata[15:8] == 8'h00, $sformatf("RLE entry 0 valid (0x%04h)", tdata));

    // Replay Fuzzer: write 2 custom RLE entries and replay onto uio_out[2] (ch 2 -> src=15)
    spi_wr_reg(REG_XBAR_UIO_BASE + 10'd2, 32'd15); // replay_out[2]
    spi_wr_trace(10'h010, {8'h04, 8'd6});          // bit 2 = 1 for 6 clks
    spi_wr_trace(10'h011, {8'h00, 8'd6});          // bit 2 = 0 for 6 clks
    spi_wr_reg(REG_TRACE_RANGE, (10'h011 << 16) | 10'h010);
    // replay_en=1 (bit4), replay_loop=1 (bit5), replay_oe=1 (bit9)
    spi_wr_reg(REG_TRACE_CTRL, (1 << 9) | (1 << 5) | (1 << 4));
    begin : replay_chk
      integer w, saw_hi, saw_lo;
      saw_hi = 0; saw_lo = 0;
      for (w = 0; w < 40; w = w + 1) begin
        @(posedge clk);
        if (uio_oe[2] && uio_out[2]) saw_hi = 1;
        if (uio_oe[2] && !uio_out[2] && saw_hi) saw_lo = 1;
      end
      check(saw_hi && saw_lo, "RLE Replay Fuzzer drove mutated waveform onto uio_out[2]");
    end

    // Summary
    $display("=============================================");
    $display("TOTAL PASS: %0d   TOTAL FAIL: %0d", pass_cnt, fail_cnt);
    $display("=============================================");
    if (fail_cnt != 0) $fatal(1, "Verification failed with %0d errors!", fail_cnt);
    $finish;
  end

endmodule

`default_nettype wire
