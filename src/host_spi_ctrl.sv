// SPDX-License-Identifier: Apache-2.0
// RP2350 Host SPI Slave Controller (Mode 0, synchronous to 60 MHz clk)
//
// Frame format (MSB first, variable burst length while CS_N is low):
//   Byte 0:   cmd[7:0]
//   Byte 1:   {6'b0, addr[9:8]} (for FIFO cmds: {6'b0, thread_id[1:0]})
//   Byte 2:   addr[7:0]
//   Write cmds (0x01, 0x03, 0x07): Byte 3..6 = data[31:0] MSB first (repeats with addr+1)
//   Write trace (0x05):            Byte 3..4 = data[15:0] MSB first (repeats with addr+1)
//   Read cmds  (0x02, 0x04, 0x08): Byte 3 = dummy turnaround byte (issues read on Byte 2 end),
//                                  Byte 4..7 = rdata[31:0] MSB first (repeats with addr+1)
//   Read trace (0x06):             Byte 3 = dummy turnaround byte,
//                                  Byte 4..5 = rdata[15:0] MSB first (repeats with addr+1)
//   Soft reset (0x0F):             Pulses soft_rst_pulse at end of Byte 0

`default_nettype none

module host_spi_ctrl (
    input  logic        clk,
    input  logic        rst_n,

    // SPI Pins (from RP2350)
    input  logic        spi_sclk,
    input  logic        spi_cs_n,
    input  logic        spi_mosi,
    output logic        spi_miso,

    // Program SRAM host port
    output logic        prog_req,
    output logic        prog_we,
    output logic [9:0]  prog_addr,
    output logic [31:0] prog_wdata,
    input  logic [31:0] prog_rdata,
    input  logic        prog_rvalid,

    // Trace SRAM host port
    output logic        trace_req,
    output logic        trace_we,
    output logic [9:0]  trace_addr,
    output logic [15:0] trace_wdata,
    input  logic [15:0] trace_rdata,
    input  logic        trace_rvalid,

    // Control/Config register bus
    output logic        reg_we,
    output logic        reg_re,
    output logic [9:0]  reg_addr,
    output logic [31:0] reg_wdata,
    input  logic [31:0] reg_rdata,

    // Thread FIFO host access
    output logic        fifo_push_en,
    output logic        fifo_pop_en,
    output logic [1:0]  fifo_tid,
    output logic [31:0] fifo_wdata,
    input  logic [31:0] fifo_rdata,

    // Soft reset pulse
    output logic        soft_rst_pulse
);

`include "proto_emu_defs.svh"

  // 2-FF synchronizers for asynchronous SPI inputs
  logic [2:0] sclk_sync;
  logic [1:0] csn_sync;
  logic [1:0] mosi_sync;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sclk_sync <= 3'b000;
      csn_sync  <= 2'b11;
      mosi_sync <= 2'b00;
    end else begin
      sclk_sync <= {sclk_sync[1:0], spi_sclk};
      csn_sync  <= {csn_sync[0], spi_cs_n};
      mosi_sync <= {mosi_sync[0], spi_mosi};
    end
  end

  wire sclk_rise = (sclk_sync[2:1] == 2'b01);
  wire sclk_fall = (sclk_sync[2:1] == 2'b10);
  wire cs_active = !csn_sync[1];
  wire mosi_bit  = mosi_sync[1];

  localparam logic [2:0] ST_CMD      = 3'd0;
  localparam logic [2:0] ST_ADDR_HI  = 3'd1;
  localparam logic [2:0] ST_ADDR_LO  = 3'd2;
  localparam logic [2:0] ST_WR_DATA  = 3'd3;
  localparam logic [2:0] ST_RD_DUMMY = 3'd4;
  localparam logic [2:0] ST_RD_DATA  = 3'd5;

  logic [2:0]  state;
  logic [7:0]  cmd_reg;
  logic [9:0]  addr_reg;
  logic [2:0]  bit_cnt;
  logic [1:0]  byte_cnt;
  logic [7:0]  rx_shift;
  logic [31:0] data_shift;
  logic [31:0] rdata_buf;
  logic [31:0] rdata_next;
  logic        rdata_next_valid;
  logic        miso_q;
  logic        rd_wait_prog;
  logic        rd_wait_trace;
  logic        rd_issue_pend;
  logic        rd_issue_pop;
  logic [9:0]  wr_addr_q;
  logic        wr_active_q;

  wire is_16bit_cmd = (cmd_reg == SPI_CMD_WR_TRACE) || (cmd_reg == SPI_CMD_RD_TRACE);
  wire is_rd_cmd    = (cmd_reg == SPI_CMD_RD_PROG)  || (cmd_reg == SPI_CMD_RD_REG) ||
                      (cmd_reg == SPI_CMD_RD_TRACE) || (cmd_reg == SPI_CMD_POP_RX);
  wire is_wr_cmd    = (cmd_reg == SPI_CMD_WR_PROG)  || (cmd_reg == SPI_CMD_WR_REG) ||
                      (cmd_reg == SPI_CMD_WR_TRACE) || (cmd_reg == SPI_CMD_PUSH_TX);

  assign spi_miso   = cs_active ? miso_q : 1'b0;
  assign prog_addr  = wr_active_q ? wr_addr_q : addr_reg;
  assign trace_addr = wr_active_q ? wr_addr_q : addr_reg;
  assign reg_addr   = wr_active_q ? wr_addr_q : addr_reg;
  assign fifo_tid   = addr_reg[1:0];

  wire [7:0] rx_byte_next = {rx_shift[6:0], mosi_bit};

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state          <= ST_CMD;
      cmd_reg        <= 8'h00;
      addr_reg       <= 10'h000;
      bit_cnt        <= 3'd0;
      byte_cnt       <= 2'd0;
      rx_shift       <= 8'h00;
      data_shift     <= 32'h0;
      rdata_buf      <= 32'h0;
      rdata_next     <= 32'h0;
      rdata_next_valid <= 1'b0;
      miso_q         <= 1'b0;
      rd_wait_prog   <= 1'b0;
      rd_wait_trace  <= 1'b0;
      rd_issue_pend  <= 1'b0;
      rd_issue_pop   <= 1'b0;
      wr_addr_q      <= 10'd0;
      wr_active_q    <= 1'b0;

      prog_req       <= 1'b0;
      prog_we        <= 1'b0;
      prog_wdata     <= 32'h0;
      trace_req      <= 1'b0;
      trace_we       <= 1'b0;
      trace_wdata    <= 16'h0;
      reg_we         <= 1'b0;
      reg_re         <= 1'b0;
      reg_wdata      <= 32'h0;
      fifo_push_en   <= 1'b0;
      fifo_pop_en    <= 1'b0;
      fifo_wdata     <= 32'h0;
      soft_rst_pulse <= 1'b0;
    end else begin
      // Single-cycle pulse defaults
      prog_req       <= 1'b0;
      prog_we        <= 1'b0;
      trace_req      <= 1'b0;
      trace_we       <= 1'b0;
      reg_we         <= 1'b0;
      reg_re         <= 1'b0;
      fifo_push_en   <= 1'b0;
      fifo_pop_en    <= 1'b0;
      soft_rst_pulse <= 1'b0;
      wr_active_q    <= 1'b0;

      // Capture SRAM read responses when ready
      if (rd_issue_pend) begin
        rd_issue_pend <= 1'b0;
        if (cmd_reg == SPI_CMD_RD_PROG) begin
          prog_req     <= 1'b1;
          prog_we      <= 1'b0;
          rd_wait_prog <= 1'b1;
        end else if (cmd_reg == SPI_CMD_RD_TRACE) begin
          trace_req     <= 1'b1;
          trace_we      <= 1'b0;
          rd_wait_trace <= 1'b1;
        end else if (cmd_reg == SPI_CMD_RD_REG) begin
          reg_re <= 1'b1;
          if (state == ST_RD_DATA) begin
            rdata_next       <= reg_rdata;
            rdata_next_valid <= 1'b1;
          end else begin
            rdata_buf <= reg_rdata;
          end
        end else if (cmd_reg == SPI_CMD_POP_RX) begin
          if (state == ST_RD_DATA) begin
            rdata_next       <= fifo_rdata;
            rdata_next_valid <= 1'b1;
          end else begin
            rdata_buf <= fifo_rdata;
          end
          rd_issue_pop <= 1'b1;
        end
      end

      if (rd_issue_pop) begin
        rd_issue_pop <= 1'b0;
        fifo_pop_en  <= 1'b1;
      end

      if (rd_wait_prog && prog_rvalid) begin
        if (state == ST_RD_DATA) begin
          rdata_next       <= prog_rdata;
          rdata_next_valid <= 1'b1;
        end else begin
          rdata_buf <= prog_rdata;
        end
        rd_wait_prog <= 1'b0;
      end
      if (rd_wait_trace && trace_rvalid) begin
        if (state == ST_RD_DATA) begin
          rdata_next       <= {trace_rdata, 16'h0000};
          rdata_next_valid <= 1'b1;
        end else begin
          rdata_buf <= {trace_rdata, 16'h0000};
        end
        rd_wait_trace <= 1'b0;
      end

      if (!cs_active) begin
        state            <= ST_CMD;
        bit_cnt          <= 3'd0;
        byte_cnt         <= 2'd0;
        rx_shift         <= 8'h00;
        miso_q           <= 1'b0;
        rd_wait_prog     <= 1'b0;
        rd_wait_trace    <= 1'b0;
        rd_issue_pend    <= 1'b0;
        rd_issue_pop     <= 1'b0;
        rdata_next_valid <= 1'b0;
      end else begin
        // Shift out MISO on falling edge of SCLK (Mode 0)
        if (sclk_fall) begin
          if (state == ST_RD_DATA) begin
            miso_q    <= rdata_buf[31];
            rdata_buf <= {rdata_buf[30:0], 1'b0};
          end else begin
            miso_q <= 1'b0;
          end
        end

        // Sample MOSI on rising edge of SCLK (Mode 0)
        if (sclk_rise) begin
          rx_shift <= rx_byte_next;
          if (bit_cnt != 3'd7) begin
            bit_cnt <= bit_cnt + 3'd1;
          end else begin
            bit_cnt <= 3'd0;
            case (state)
              ST_CMD: begin
                cmd_reg  <= rx_byte_next;
                byte_cnt <= 2'd0;
                if (rx_byte_next == SPI_CMD_SOFT_RST) begin
                  soft_rst_pulse <= 1'b1;
                  state          <= ST_CMD;
                end else if (rx_byte_next == SPI_CMD_NOP) begin
                  state <= ST_CMD;
                end else begin
                  state <= ST_ADDR_HI;
                end
              end

              ST_ADDR_HI: begin
                addr_reg[9:8] <= rx_byte_next[1:0];
                state         <= ST_ADDR_LO;
              end

              ST_ADDR_LO: begin
                addr_reg[7:0] <= rx_byte_next;
                byte_cnt      <= 2'd0;
                data_shift    <= 32'h0;
                if (is_wr_cmd) begin
                  state <= ST_WR_DATA;
                end else if (is_rd_cmd) begin
                  // Defer read by 1 sys_clk so addr_reg[7:0] settles first
                  rd_issue_pend <= 1'b1;
                  state         <= ST_RD_DUMMY;
                end else begin
                  state <= ST_CMD;
                end
              end

              ST_WR_DATA: begin
                data_shift <= {data_shift[23:0], rx_byte_next};
                if ((is_16bit_cmd && byte_cnt == 2'd1) ||
                    (!is_16bit_cmd && byte_cnt == 2'd3)) begin
                  byte_cnt <= 2'd0;
                  if (cmd_reg == SPI_CMD_WR_PROG) begin
                    prog_req    <= 1'b1;
                    prog_we     <= 1'b1;
                    prog_wdata  <= {data_shift[23:0], rx_byte_next};
                    wr_addr_q   <= addr_reg;
                    wr_active_q <= 1'b1;
                  end else if (cmd_reg == SPI_CMD_WR_TRACE) begin
                    trace_req   <= 1'b1;
                    trace_we    <= 1'b1;
                    trace_wdata <= {data_shift[7:0], rx_byte_next};
                    wr_addr_q   <= addr_reg;
                    wr_active_q <= 1'b1;
                  end else if (cmd_reg == SPI_CMD_WR_REG) begin
                    reg_we      <= 1'b1;
                    reg_wdata   <= {data_shift[23:0], rx_byte_next};
                    wr_addr_q   <= addr_reg;
                    wr_active_q <= 1'b1;
                  end else if (cmd_reg == SPI_CMD_PUSH_TX) begin
                    fifo_push_en <= 1'b1;
                    fifo_wdata   <= {data_shift[23:0], rx_byte_next};
                  end
                  // Auto-increment address for burst writes (except FIFO push)
                  if (cmd_reg != SPI_CMD_PUSH_TX) begin
                    addr_reg <= addr_reg + 10'd1;
                  end
                end else begin
                  byte_cnt <= byte_cnt + 2'd1;
                end
              end

              ST_RD_DUMMY: begin
                // Wait for SRAM read or combinational reg/FIFO data (already latched)
                byte_cnt <= 2'd0;
                state    <= ST_RD_DATA;
              end

              ST_RD_DATA: begin
                // Prefetch next burst word 1 byte early for non-destructive reads
                if (cmd_reg != SPI_CMD_POP_RX) begin
                  if ((is_16bit_cmd && byte_cnt == 2'd0) ||
                      (!is_16bit_cmd && byte_cnt == 2'd2)) begin
                    addr_reg      <= addr_reg + 10'd1;
                    rd_issue_pend <= 1'b1;
                  end
                end
                if ((is_16bit_cmd && byte_cnt == 2'd1) ||
                    (!is_16bit_cmd && byte_cnt == 2'd3)) begin
                  byte_cnt <= 2'd0;
                  if (cmd_reg != SPI_CMD_POP_RX && rdata_next_valid) begin
                    rdata_buf        <= rdata_next;
                    rdata_next_valid <= 1'b0;
                  end
                end else begin
                  byte_cnt <= byte_cnt + 2'd1;
                end
              end

              default: state <= ST_CMD;
            endcase
          end
        end
      end
    end
  end

  // Unused input check
  wire _unused = &{1'b0};

endmodule

`default_nettype wire
