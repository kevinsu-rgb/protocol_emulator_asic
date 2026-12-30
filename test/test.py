# SPDX-FileCopyrightText: © 2026 Kevin Su
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

# Host SPI Commands (proto_emu_pkg.sv)
SPI_CMD_WR_PROG = 0x01
SPI_CMD_RD_PROG = 0x02
SPI_CMD_WR_REG = 0x03
SPI_CMD_RD_REG = 0x04
SPI_CMD_WR_TRACE = 0x05
SPI_CMD_RD_TRACE = 0x06
SPI_CMD_PUSH_TX = 0x07
SPI_CMD_POP_RX = 0x08
SPI_CMD_SOFT_RST = 0x0F

# Register Map
REG_SYS_CTRL = 0x000
REG_SYS_STATUS = 0x001
REG_IRQ_ENABLE = 0x002
REG_IRQ_STATUS = 0x003
REG_IRQ_CODE = 0x005
REG_THREAD_PC_BASE = 0x010

REG_PHY_BASE = 0x040
PHY_OFF_CFG0 = 0x0
PHY_OFF_DPLL_IM = 0x1
PHY_OFF_DPLL_PH = 0x2
PHY_OFF_CRC_POLY = 0x3
PHY_OFF_CRC_INIT = 0x4
PHY_OFF_CRC_XOROUT = 0x5
PHY_OFF_CRC_STATE = 0x6
PHY_OFF_TX_DATA = 0x7
PHY_OFF_CMD = 0x9
PHY_OFF_STATUS = 0xA

REG_TRACE_CTRL = 0x090
REG_TRACE_RANGE = 0x091

REG_XBAR_UIO_BASE = 0x0A0
REG_XBAR_UO_BASE = 0x0A8

# ISA Opcodes
OP_SYS = 0x0
OP_ALU_RR = 0x1
OP_ALU_RI = 0x2
OP_LUI = 0x3
OP_LDM = 0x4
OP_STM = 0x5
OP_BRANCH = 0x6
OP_WAIT_TS = 0x8
OP_WAIT_FIFO = 0x9
OP_FIFO_PUSH = 0xD
OP_FIFO_POP = 0xE

SYS_HALT = 0x1
SYS_IRQ = 0x2
SYS_PIN_SET = 0x3
SYS_TS_RD = 0x5
SYS_TID = 0x6

ALU_ADD = 0x0
ALU_SUB = 0x1
ALU_OR = 0x3
ALU_XOR = 0x4
ALU_BITREV = 0xA
ALU_POPCNT = 0xF

BR_CALL = 0xE
BR_RET = 0xF


def asm_sys(sub, rd, imm):
    return ((OP_SYS & 0xF) << 28) | ((sub & 0xF) << 24) | ((rd & 0x7) << 21) | (imm & 0xFFFF)


def asm_alu_rr(op, rd, rs1, rs2):
    return (
        ((OP_ALU_RR & 0xF) << 28)
        | ((op & 0xF) << 24)
        | ((rd & 0x7) << 21)
        | ((rs1 & 0x7) << 18)
        | ((rs2 & 0x7) << 15)
    )


def asm_alu_ri(op, rd, rs1, imm):
    return (
        ((OP_ALU_RI & 0xF) << 28)
        | ((op & 0xF) << 24)
        | ((rd & 0x7) << 21)
        | ((rs1 & 0x7) << 18)
        | (imm & 0xFFFF)
    )


def asm_lui(rd, imm):
    return ((OP_LUI & 0xF) << 28) | ((rd & 0x7) << 21) | (imm & 0xFFFF)


def asm_ldm(rd, rs1, off):
    return ((OP_LDM & 0xF) << 28) | ((rd & 0x7) << 21) | ((rs1 & 0x7) << 18) | (off & 0x3FF)


def asm_stm(rs1, rs2, off):
    return ((OP_STM & 0xF) << 28) | ((rs1 & 0x7) << 18) | ((rs2 & 0x7) << 15) | (off & 0x3FF)


def asm_br(cond, tgt):
    return ((OP_BRANCH & 0xF) << 28) | ((cond & 0xF) << 24) | (tgt & 0x3FF)


def asm_wait_ts_rel(delta):
    return ((OP_WAIT_TS & 0xF) << 28) | (0x1 << 24) | (delta & 0xFFFF)


def asm_wait_fifo(mode):
    return ((OP_WAIT_FIFO & 0xF) << 28) | (mode & 0x3)


def asm_fifo_push(rs1, to_phy=0, lane=0):
    return (
        ((OP_FIFO_PUSH & 0xF) << 28)
        | ((lane & 0x3) << 25)
        | ((to_phy & 0x1) << 24)
        | ((rs1 & 0x7) << 18)
    )


def asm_fifo_pop(rd, from_phy=0, lane=0):
    return (
        ((OP_FIFO_POP & 0xF) << 28)
        | ((lane & 0x3) << 25)
        | ((from_phy & 0x1) << 24)
        | ((rd & 0x7) << 21)
    )


def ref_crc_calc(data, nbits, poly, init, xorout, width, ref_mode, lsb_first):
    mask = (1 << width) - 1
    c = init & mask
    for i in range(nbits):
        b = (data >> i) & 1 if lsb_first else (data >> (nbits - 1 - i)) & 1
        if ref_mode:
            fb = (c & 1) ^ b
            c = ((c >> 1) ^ (poly if fb else 0)) & mask
        else:
            fb = ((c >> (width - 1)) & 1) ^ b
            c = ((c << 1) ^ (poly if fb else 0)) & mask
    return (c ^ xorout) & mask


class HostSPI:
    """Bit-banged SPI Mode 0 driver matching ui_in[2:0] / uo_out[0]."""

    def __init__(self, dut):
        self.dut = dut
        self.ui_in = 0b0000_0010  # CS_N high

    def _apply(self):
        self.dut.ui_in.value = self.ui_in

    def _set_bit(self, idx, val):
        if val:
            self.ui_in |= 1 << idx
        else:
            self.ui_in &= ~(1 << idx)
        self._apply()

    async def cs(self, active):
        if active:
            self._set_bit(0, 0)  # SCLK low
            self._set_bit(1, 0)  # CS_N low
            await ClockCycles(self.dut.clk, 4)
        else:
            await ClockCycles(self.dut.clk, 4)
            self.ui_in = (self.ui_in & ~0b101) | 0b010  # CS_N high, SCLK/MOSI low
            self._apply()
            await ClockCycles(self.dut.clk, 4)

    async def xfer_byte(self, tx):
        rx = 0
        for b in range(7, -1, -1):
            self._set_bit(2, (tx >> b) & 1)  # MOSI setup
            await ClockCycles(self.dut.clk, 4)
            self._set_bit(0, 1)  # SCLK rise (DUT samples MOSI)
            await ClockCycles(self.dut.clk, 4)
            miso = int(self.dut.uo_out.value) & 1
            rx |= miso << b
            self._set_bit(0, 0)  # SCLK fall (DUT shifts MISO)
        return rx

    async def wr_reg(self, addr, data):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_WR_REG)
        await self.xfer_byte((addr >> 8) & 0x3)
        await self.xfer_byte(addr & 0xFF)
        for shift in (24, 16, 8, 0):
            await self.xfer_byte((data >> shift) & 0xFF)
        await self.cs(False)

    async def rd_reg(self, addr):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_RD_REG)
        await self.xfer_byte((addr >> 8) & 0x3)
        await self.xfer_byte(addr & 0xFF)
        await self.xfer_byte(0x00)  # dummy turnaround
        val = 0
        for shift in (24, 16, 8, 0):
            val |= (await self.xfer_byte(0x00)) << shift
        await self.cs(False)
        return val

    async def wr_prog(self, addr, data):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_WR_PROG)
        await self.xfer_byte((addr >> 8) & 0x3)
        await self.xfer_byte(addr & 0xFF)
        for shift in (24, 16, 8, 0):
            await self.xfer_byte((data >> shift) & 0xFF)
        await self.cs(False)

    async def rd_prog(self, addr):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_RD_PROG)
        await self.xfer_byte((addr >> 8) & 0x3)
        await self.xfer_byte(addr & 0xFF)
        await self.xfer_byte(0x00)
        val = 0
        for shift in (24, 16, 8, 0):
            val |= (await self.xfer_byte(0x00)) << shift
        await self.cs(False)
        return val

    async def wr_trace(self, addr, data):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_WR_TRACE)
        await self.xfer_byte((addr >> 8) & 0x3)
        await self.xfer_byte(addr & 0xFF)
        await self.xfer_byte((data >> 8) & 0xFF)
        await self.xfer_byte(data & 0xFF)
        await self.cs(False)

    async def rd_trace(self, addr):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_RD_TRACE)
        await self.xfer_byte((addr >> 8) & 0x3)
        await self.xfer_byte(addr & 0xFF)
        await self.xfer_byte(0x00)
        hi = await self.xfer_byte(0x00)
        lo = await self.xfer_byte(0x00)
        await self.cs(False)
        return (hi << 8) | lo

    async def push_tx(self, tid, data):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_PUSH_TX)
        await self.xfer_byte(0x00)
        await self.xfer_byte(tid & 0x3)
        for shift in (24, 16, 8, 0):
            await self.xfer_byte((data >> shift) & 0xFF)
        await self.cs(False)

    async def pop_rx(self, tid):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_POP_RX)
        await self.xfer_byte(0x00)
        await self.xfer_byte(tid & 0x3)
        await self.xfer_byte(0x00)
        val = 0
        for shift in (24, 16, 8, 0):
            val |= (await self.xfer_byte(0x00)) << shift
        await self.cs(False)
        return val

    async def soft_reset(self):
        await self.cs(True)
        await self.xfer_byte(SPI_CMD_SOFT_RST)
        await self.cs(False)
        await ClockCycles(self.dut.clk, 6)


async def reset_dut(dut):
    clock = Clock(dut.clk, 16, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0b0000_0010  # CS_N high
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return HostSPI(dut)


@cocotb.test()
async def test_spi_bootloader(dut):
    spi = await reset_dut(dut)

    # Verify reset output state
    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_oe.value) == 0

    # Program SRAM single R/W
    await spi.wr_prog(0x000, 0xDEAD_BEEF)
    await spi.wr_prog(0x3FF, 0xCAFE_BABE)
    assert await spi.rd_prog(0x000) == 0xDEAD_BEEF
    assert await spi.rd_prog(0x3FF) == 0xCAFE_BABE

    # Program SRAM burst R/W
    await spi.cs(True)
    await spi.xfer_byte(SPI_CMD_WR_PROG)
    await spi.xfer_byte(0x00)
    await spi.xfer_byte(0x20)
    for k in range(4):
        word = 0xA000_0000 + k
        for shift in (24, 16, 8, 0):
            await spi.xfer_byte((word >> shift) & 0xFF)
    await spi.cs(False)

    await spi.cs(True)
    await spi.xfer_byte(SPI_CMD_RD_PROG)
    await spi.xfer_byte(0x00)
    await spi.xfer_byte(0x20)
    await spi.xfer_byte(0x00)
    for k in range(4):
        word = 0
        for shift in (24, 16, 8, 0):
            word |= (await spi.xfer_byte(0x00)) << shift
        assert word == 0xA000_0000 + k
    await spi.cs(False)

    # Trace SRAM R/W
    await spi.wr_trace(0x000, 0xA55A)
    await spi.wr_trace(0x3FF, 0x5AA5)
    assert await spi.rd_trace(0x000) == 0xA55A
    assert await spi.rd_trace(0x3FF) == 0x5AA5

    # Soft reset clears SYS_CTRL
    await spi.wr_reg(REG_SYS_CTRL, 0x0000_001F)
    assert await spi.rd_reg(REG_SYS_CTRL) == 0x0000_001F
    await spi.soft_reset()
    assert await spi.rd_reg(REG_SYS_CTRL) == 0x0


@cocotb.test()
async def test_barrel_core_4_threads(dut):
    spi = await reset_dut(dut)

    # T0 @ 0x000: ALU + POPCNT + BITREV + FIFO push + IRQ 0x42 + HALT
    await spi.wr_prog(0x000, asm_lui(1, 0x000F))
    await spi.wr_prog(0x001, asm_alu_ri(ALU_OR, 1, 1, 0x00A5))
    await spi.wr_prog(0x002, asm_alu_rr(ALU_POPCNT, 2, 1, 0))
    await spi.wr_prog(0x003, asm_alu_rr(ALU_BITREV, 4, 1, 0))
    await spi.wr_prog(0x004, asm_fifo_push(2))
    await spi.wr_prog(0x005, asm_fifo_push(4))
    await spi.wr_prog(0x006, asm_sys(SYS_IRQ, 0, 0x0042))
    await spi.wr_prog(0x007, asm_sys(SYS_HALT, 0, 0))

    # T1 @ 0x040: CALL/RET + STM/LDM scratchpad @ 0x200
    await spi.wr_prog(0x040, asm_alu_ri(ALU_ADD, 1, 0, 100))
    await spi.wr_prog(0x041, asm_br(BR_CALL, 0x050))
    await spi.wr_prog(0x042, asm_stm(0, 1, 0x200))
    await spi.wr_prog(0x043, asm_ldm(2, 0, 0x200))
    await spi.wr_prog(0x044, asm_fifo_push(2))
    await spi.wr_prog(0x045, asm_sys(SYS_HALT, 0, 0))
    await spi.wr_prog(0x050, asm_alu_ri(ALU_ADD, 1, 1, 23))
    await spi.wr_prog(0x051, asm_br(BR_RET, 0x000))

    # T2 @ 0x080: WAIT_FIFO + pop + XOR 0x55AA + push + HALT
    await spi.wr_prog(0x080, asm_wait_fifo(0))
    await spi.wr_prog(0x081, asm_fifo_pop(1))
    await spi.wr_prog(0x082, asm_alu_ri(ALU_XOR, 2, 1, 0x55AA))
    await spi.wr_prog(0x083, asm_fifo_push(2))
    await spi.wr_prog(0x084, asm_sys(SYS_HALT, 0, 0))

    # T3 @ 0x0C0: WAIT_TIMESTAMP + TID + PIN_SET + HALT
    await spi.wr_prog(0x0C0, asm_sys(SYS_TS_RD, 1, 0))
    await spi.wr_prog(0x0C1, asm_wait_ts_rel(40))
    await spi.wr_prog(0x0C2, asm_sys(SYS_TS_RD, 2, 0))
    await spi.wr_prog(0x0C3, asm_alu_rr(ALU_SUB, 3, 2, 1))
    await spi.wr_prog(0x0C4, asm_sys(SYS_TID, 4, 0))
    await spi.wr_prog(0x0C5, asm_sys(SYS_PIN_SET, 0, 0b0011))
    await spi.wr_prog(0x0C6, asm_fifo_push(3))
    await spi.wr_prog(0x0C7, asm_fifo_push(4))
    await spi.wr_prog(0x0C8, asm_sys(SYS_HALT, 0, 0))

    await spi.wr_reg(REG_XBAR_UO_BASE + 0, 11)  # T3 pin_out -> uo_out[2]
    await spi.wr_reg(REG_IRQ_ENABLE, 0x1)
    await spi.wr_reg(REG_THREAD_PC_BASE + 0, 0x000)
    await spi.wr_reg(REG_THREAD_PC_BASE + 1, 0x040)
    await spi.wr_reg(REG_THREAD_PC_BASE + 2, 0x080)
    await spi.wr_reg(REG_THREAD_PC_BASE + 3, 0x0C0)
    await spi.wr_reg(REG_SYS_CTRL, 0x1F)

    await ClockCycles(dut.clk, 120)
    sts = await spi.rd_reg(REG_SYS_STATUS)
    assert (sts & 0xF) == 0b1011, f"Expected T0,T1,T3 halted, got {sts & 0xF:#06b}"
    assert (sts >> 6) & 1 == 1, "Expected T2 waiting on FIFO"
    assert ((int(dut.uo_out.value) >> 1) & 1) == 1, "HOST_IRQ not asserted by T0"
    assert ((int(dut.uo_out.value) >> 2) & 1) == 1, "T3 PIN_SET did not drive uo_out[2]"

    await spi.push_tx(2, 0x0000_AA55)
    await ClockCycles(dut.clk, 40)
    sts = await spi.rd_reg(REG_SYS_STATUS)
    assert (sts & 0xF) == 0b1111

    assert await spi.pop_rx(0) == 8
    assert await spi.pop_rx(0) == 0xA500_F000
    assert await spi.pop_rx(1) == 123
    assert await spi.pop_rx(2) == 0x0000_FFFF
    assert await spi.pop_rx(3) >= 40
    assert await spi.pop_rx(3) == 3
    assert (await spi.rd_reg(REG_IRQ_CODE) & 0xFF) == 0x42
    await spi.wr_reg(REG_IRQ_STATUS, 0x1)
    assert ((int(dut.uo_out.value) >> 1) & 1) == 0


@cocotb.test()
async def test_phy_crc_and_rle_replay(dut):
    spi = await reset_dut(dut)

    # Generic CRC check across USB CRC5, CAN CRC15, USB CRC16, Ethernet CRC32
    cases = [
        ("USB_CRC5", 0x0000_0715, 11, 0x0000_0014, 0x1F, 0x1F, 5, 1, 1),
        ("CAN_CRC15", 0x00AA_55F0, 24, 0x0000_4599, 0x0, 0x0, 15, 0, 0),
        ("USB_CRC16", 0x0000_BEEF, 16, 0x0000_A001, 0xFFFF, 0xFFFF, 16, 1, 1),
        ("ETH_CRC32", 0x3433_3231, 32, 0xEDB8_8320, 0xFFFF_FFFF, 0xFFFF_FFFF, 32, 1, 1),
    ]
    for name, data, nbits, poly, init, xorout, width, ref_mode, lsb_first in cases:
        cfg0 = (1 << 31) | ((width - 1) << 24) | (ref_mode << 21) | (1 << 20) | (lsb_first << 2)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, cfg0)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, (4 << 16) | 1)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_PH, (0 << 24) | (1 << 16) | 2)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CRC_POLY, poly)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CRC_INIT, init)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CRC_XOROUT, xorout)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_TX_DATA, data)
        await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CMD, (1 << 12) | (1 << 9) | (1 << 7) | (nbits - 1))
        await ClockCycles(dut.clk, nbits * 4 + 20)
        sts = await spi.rd_reg(REG_PHY_BASE + PHY_OFF_STATUS)
        got = await spi.rd_reg(REG_PHY_BASE + PHY_OFF_CRC_STATE)
        exp = ref_crc_calc(data, nbits, poly, init, xorout, width, ref_mode, lsb_first)
        assert (sts >> 3) & 1 == 1, f"{name} shift_done not set"
        assert got == exp, f"{name} mismatch: got={got:#010x} exp={exp:#010x}"

    # RLE Replay sanity check on uio_out[2]
    await spi.soft_reset()
    await spi.wr_reg(REG_XBAR_UIO_BASE + 2, 15)  # replay_out[2]
    await spi.wr_trace(0x010, (0x04 << 8) | 6)
    await spi.wr_trace(0x011, (0x00 << 8) | 6)
    await spi.wr_reg(REG_TRACE_RANGE, (0x011 << 16) | 0x010)
    await spi.wr_reg(REG_TRACE_CTRL, (1 << 9) | (1 << 5) | (1 << 4))

    saw_hi = False
    saw_lo = False
    for _ in range(40):
        await ClockCycles(dut.clk, 1)
        oe = (int(dut.uio_oe.value) >> 2) & 1
        out = (int(dut.uio_out.value) >> 2) & 1
        if oe and out:
            saw_hi = True
        if oe and not out and saw_hi:
            saw_lo = True
    assert saw_hi and saw_lo, "RLE replay did not toggle uio_out[2]"
