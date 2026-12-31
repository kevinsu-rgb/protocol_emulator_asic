# SPDX-FileCopyrightText: © 2026 Kevin Su
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
import re

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge


def _load_svh_defs(svh_path: Path) -> dict[str, int]:
    """Parse integer localparams from src/proto_emu_defs.svh (single source of truth)."""
    pattern = re.compile(
        r"^\s*localparam\s+(?:int|logic\s*(?:\[[^\]]+\])?)\s+(\w+)\s*=\s*([^;]+);",
        re.MULTILINE,
    )
    bases = {"h": 16, "b": 2, "d": 10}
    defs: dict[str, int] = {}
    text = svh_path.read_text(encoding="utf-8")
    for name, raw_val in pattern.findall(text):
        cleaned = raw_val.strip().replace("_", "")
        if "'" in cleaned:
            _, rest = cleaned.split("'", 1)
            base_char = rest[0].lower()
            if base_char in bases:
                defs[name] = int(rest[1:], bases[base_char])
                continue
        defs[name] = int(cleaned, 10)
    return defs


DEFS = _load_svh_defs(Path(__file__).resolve().parent.parent / "src" / "proto_emu_defs.svh")

# Host SPI Commands
SPI_CMD_WR_PROG = DEFS["SPI_CMD_WR_PROG"]
SPI_CMD_RD_PROG = DEFS["SPI_CMD_RD_PROG"]
SPI_CMD_WR_REG = DEFS["SPI_CMD_WR_REG"]
SPI_CMD_RD_REG = DEFS["SPI_CMD_RD_REG"]
SPI_CMD_WR_TRACE = DEFS["SPI_CMD_WR_TRACE"]
SPI_CMD_RD_TRACE = DEFS["SPI_CMD_RD_TRACE"]
SPI_CMD_PUSH_TX = DEFS["SPI_CMD_PUSH_TX"]
SPI_CMD_POP_RX = DEFS["SPI_CMD_POP_RX"]
SPI_CMD_SOFT_RST = DEFS["SPI_CMD_SOFT_RST"]

# Register Map
REG_SYS_CTRL = DEFS["REG_SYS_CTRL"]
REG_SYS_STATUS = DEFS["REG_SYS_STATUS"]
REG_IRQ_ENABLE = DEFS["REG_IRQ_ENABLE"]
REG_IRQ_STATUS = DEFS["REG_IRQ_STATUS"]
REG_IRQ_CODE = DEFS["REG_IRQ_CODE"]
REG_THREAD_PC_BASE = DEFS["REG_THREAD_PC_BASE"]

REG_PHY_BASE = DEFS["REG_PHY_BASE"]
PHY_OFF_CFG0 = DEFS["PHY_OFF_CFG0"]
PHY_OFF_DPLL_IM = DEFS["PHY_OFF_DPLL_IM"]
PHY_OFF_DPLL_PH = DEFS["PHY_OFF_DPLL_PH"]
PHY_OFF_CRC_POLY = DEFS["PHY_OFF_CRC_POLY"]
PHY_OFF_CRC_INIT = DEFS["PHY_OFF_CRC_INIT"]
PHY_OFF_CRC_XOROUT = DEFS["PHY_OFF_CRC_XOROUT"]
PHY_OFF_CRC_STATE = DEFS["PHY_OFF_CRC_STATE"]
PHY_OFF_TX_DATA = DEFS["PHY_OFF_TX_DATA"]
PHY_OFF_CMD = DEFS["PHY_OFF_CMD"]
PHY_OFF_STATUS = DEFS["PHY_OFF_STATUS"]

REG_MITM_CTRL = DEFS["REG_MITM_CTRL"]
REG_MITM_LEN_DELAY = DEFS["REG_MITM_LEN_DELAY"]
REG_MITM_PATTERN = DEFS["REG_MITM_PATTERN"]
REG_MITM_MASK = DEFS["REG_MITM_MASK"]
REG_MITM_STATUS = DEFS["REG_MITM_STATUS"]

REG_TRACE_CTRL = DEFS["REG_TRACE_CTRL"]
REG_TRACE_RANGE = DEFS["REG_TRACE_RANGE"]
REG_TRACE_ENTRY_CNT = DEFS["REG_TRACE_ENTRY_CNT"]

REG_XBAR_UIO_BASE = DEFS["REG_XBAR_UIO_BASE"]
REG_XBAR_UO_BASE = DEFS["REG_XBAR_UO_BASE"]
REG_XBAR_PHY_RX_BASE = DEFS["REG_XBAR_PHY_RX_BASE"]

# ISA Opcodes
OP_SYS = DEFS["OP_SYS"]
OP_ALU_RR = DEFS["OP_ALU_RR"]
OP_ALU_RI = DEFS["OP_ALU_RI"]
OP_LUI = DEFS["OP_LUI"]
OP_LDM = DEFS["OP_LDM"]
OP_STM = DEFS["OP_STM"]
OP_BRANCH = DEFS["OP_BRANCH"]
OP_WAIT_PIN = DEFS["OP_WAIT_PIN"]
OP_WAIT_TS = DEFS["OP_WAIT_TS"]
OP_WAIT_FIFO = DEFS["OP_WAIT_FIFO"]
OP_WAIT_PHY = DEFS["OP_WAIT_PHY"]
OP_PHY_CMD = DEFS["OP_PHY_CMD"]
OP_FIFO_PUSH = DEFS["OP_FIFO_PUSH"]
OP_FIFO_POP = DEFS["OP_FIFO_POP"]

SYS_HALT = DEFS["SYS_HALT"]
SYS_IRQ = DEFS["SYS_IRQ"]
SYS_PIN_SET = DEFS["SYS_PIN_SET"]
SYS_TS_RD = DEFS["SYS_TS_RD"]
SYS_TID = DEFS["SYS_TID"]

ALU_ADD = DEFS["ALU_ADD"]
ALU_SUB = DEFS["ALU_SUB"]
ALU_OR = DEFS["ALU_OR"]
ALU_XOR = DEFS["ALU_XOR"]
ALU_BITREV = DEFS["ALU_BITREV"]
ALU_PARITY = DEFS["ALU_PARITY"]
ALU_POPCNT = DEFS["ALU_POPCNT"]

BR_CALL = DEFS["BR_CALL"]
BR_RET = DEFS["BR_RET"]

EDGE_RISE = DEFS["EDGE_RISE"]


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


def asm_wait_pin(pin, mode, lvl):
    return ((OP_WAIT_PIN & 0xF) << 28) | ((lvl & 0x1) << 7) | ((mode & 0x3) << 5) | (pin & 0x1F)


def asm_wait_ts_rel(delta):
    return ((OP_WAIT_TS & 0xF) << 28) | (0x1 << 24) | (delta & 0xFFFF)


def asm_wait_fifo(mode):
    return ((OP_WAIT_FIFO & 0xF) << 28) | (mode & 0x3)


def asm_wait_phy(lane, mask):
    return ((OP_WAIT_PHY & 0xF) << 28) | ((lane & 0x3) << 24) | (mask & 0x1FF)


def asm_phy_cmd(lane, cmd16):
    return ((OP_PHY_CMD & 0xF) << 28) | ((lane & 0x3) << 24) | (cmd16 & 0xFFFF)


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

    def set_ui_bit(self, idx, val):
        if val:
            self.ui_in |= 1 << idx
        else:
            self.ui_in &= ~(1 << idx)
        self._apply()

    async def cs(self, active):
        if active:
            self.set_ui_bit(0, 0)  # SCLK low
            self.set_ui_bit(1, 0)  # CS_N low
            await ClockCycles(self.dut.clk, 4)
        else:
            await ClockCycles(self.dut.clk, 4)
            self.ui_in = (self.ui_in & ~0b101) | 0b010  # CS_N high, SCLK/MOSI low
            self._apply()
            await ClockCycles(self.dut.clk, 4)

    async def xfer_byte(self, tx):
        rx = 0
        for b in range(7, -1, -1):
            self.set_ui_bit(2, (tx >> b) & 1)  # MOSI setup
            await ClockCycles(self.dut.clk, 4)
            self.set_ui_bit(0, 1)  # SCLK rise (DUT samples MOSI)
            await ClockCycles(self.dut.clk, 4)
            miso = int(self.dut.uo_out.value) & 1
            rx |= miso << b
            self.set_ui_bit(0, 0)  # SCLK fall (DUT shifts MISO)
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
    # ~60.0 MHz (16.666 ns period, exact integer 8333 ps half-period)
    clock = Clock(dut.clk, 16666, unit="ps")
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
    await spi.wr_prog(0x001, 0x1234_5678)
    await spi.wr_prog(0x3FF, 0xCAFE_BABE)
    assert await spi.rd_prog(0x000) == 0xDEAD_BEEF
    assert await spi.rd_prog(0x001) == 0x1234_5678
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

    # T0 @ 0x000: ALU + POPCNT + PARITY + BITREV + FIFO push + IRQ 0x42 + HALT
    await spi.wr_prog(0x000, asm_lui(1, 0x000F))
    await spi.wr_prog(0x001, asm_alu_ri(ALU_OR, 1, 1, 0x00A5))
    await spi.wr_prog(0x002, asm_alu_rr(ALU_POPCNT, 2, 1, 0))
    await spi.wr_prog(0x003, asm_alu_rr(ALU_PARITY, 3, 1, 0))
    await spi.wr_prog(0x004, asm_alu_rr(ALU_BITREV, 4, 1, 0))
    await spi.wr_prog(0x005, asm_fifo_push(2))
    await spi.wr_prog(0x006, asm_fifo_push(4))
    await spi.wr_prog(0x007, asm_sys(SYS_IRQ, 0, 0x0042))
    await spi.wr_prog(0x008, asm_sys(SYS_HALT, 0, 0))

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

    # Dedicated ALU_PARITY check (even -> 0, odd -> 1; RX FIFO depth is 2)
    await spi.soft_reset()
    await spi.wr_prog(0x000, asm_lui(1, 0x000F))
    await spi.wr_prog(0x001, asm_alu_ri(ALU_OR, 1, 1, 0x00A5))  # 8 bits set (even)
    await spi.wr_prog(0x002, asm_alu_rr(ALU_PARITY, 2, 1, 0))
    await spi.wr_prog(0x003, asm_alu_ri(ALU_XOR, 3, 1, 0x0001))  # 7 bits set (odd)
    await spi.wr_prog(0x004, asm_alu_rr(ALU_PARITY, 4, 3, 0))
    await spi.wr_prog(0x005, asm_fifo_push(2))
    await spi.wr_prog(0x006, asm_fifo_push(4))
    await spi.wr_prog(0x007, asm_sys(SYS_HALT, 0, 0))
    await spi.wr_reg(REG_THREAD_PC_BASE + 0, 0x000)
    await spi.wr_reg(REG_SYS_CTRL, 0x03)  # run + T0
    await ClockCycles(dut.clk, 60)
    assert (await spi.rd_reg(REG_SYS_STATUS) & 0x1) == 1
    assert await spi.pop_rx(0) == 0, "Expected even ALU_PARITY == 0"
    assert await spi.pop_rx(0) == 1, "Expected odd ALU_PARITY == 1"


@cocotb.test()
async def test_wait_pin_and_phy_event(dut):
    spi = await reset_dut(dut)

    # T0 @ 0x100: WAIT_PIN_EDGE rising on proto_in[8] (ui_in[3]), push 0x77, HALT
    await spi.wr_prog(0x100, asm_wait_pin(8, EDGE_RISE, 0))
    await spi.wr_prog(0x101, asm_alu_ri(ALU_ADD, 1, 0, 0x0077))
    await spi.wr_prog(0x102, asm_fifo_push(1, to_phy=0, lane=0))
    await spi.wr_prog(0x103, asm_sys(SYS_HALT, 0, 0))

    # T1 @ 0x110: write 0xA5 to PHY lane 0, trigger 8-bit TX, WAIT_PHY_EVENT(SHIFT_DONE), push 0x88, HALT
    await spi.wr_prog(0x110, asm_alu_ri(ALU_ADD, 1, 0, 0x00A5))
    await spi.wr_prog(0x111, asm_fifo_push(1, to_phy=1, lane=0))
    await spi.wr_prog(0x112, asm_phy_cmd(0, 0x1087))  # clr_evt | tx_start | len=8 (7)
    await spi.wr_prog(0x113, asm_wait_phy(0, 0x001))  # wait SHIFT_DONE
    await spi.wr_prog(0x114, asm_alu_ri(ALU_ADD, 2, 0, 0x0088))
    await spi.wr_prog(0x115, asm_fifo_push(2, to_phy=0, lane=0))
    await spi.wr_prog(0x116, asm_sys(SYS_HALT, 0, 0))

    # Configure PHY lane 0 enabled, NRZ, 4 clks/bit
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, 0x8000_0000)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, (4 << 16) | 1)
    await spi.wr_reg(REG_THREAD_PC_BASE + 0, 0x100)
    await spi.wr_reg(REG_THREAD_PC_BASE + 1, 0x110)
    await spi.wr_reg(REG_SYS_CTRL, 0x0000_0007)  # run + T0 + T1

    await ClockCycles(dut.clk, 25)
    sts = await spi.rd_reg(REG_SYS_STATUS)
    assert (sts >> 4) & 1 == 1, "T0 should be sleeping on WAIT_PIN_EDGE"

    # Generate rising edge on ui_in[3] (proto_in[8])
    spi.set_ui_bit(3, 1)
    await ClockCycles(dut.clk, 60)
    spi.set_ui_bit(3, 0)

    sts = await spi.rd_reg(REG_SYS_STATUS)
    assert (sts & 0x3) == 0b11, f"T0 & T1 should both wake and halt, got {sts & 0xF:#06b}"
    assert await spi.pop_rx(0) == 0x77, "T0 WAIT_PIN_EDGE did not push 0x77"
    assert await spi.pop_rx(1) == 0x88, "T1 WAIT_PHY_EVENT did not push 0x88"


@cocotb.test()
async def test_phy_generic_crc(dut):
    spi = await reset_dut(dut)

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


@cocotb.test()
async def test_phy_primitives(dut):
    spi = await reset_dut(dut)

    # 5a: OE Turnaround (Hi-Z after 4-bit shift for 10 clocks)
    await spi.wr_reg(REG_XBAR_UIO_BASE + 0, 0)  # uio[0] = lane 0 tx_out
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, 0x8000_0000)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, (4 << 16) | 1)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_PH, (10 << 24) | (1 << 16) | 2)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_TX_DATA, 0x0000_000A)

    async def watch_oe_turnaround():
        saw_oe_hi = False
        saw_oe_drop = False
        for _ in range(600):
            await RisingEdge(dut.clk)
            oe0 = int(dut.uio_oe.value) & 1
            if oe0:
                saw_oe_hi = True
            if saw_oe_hi and not oe0:
                saw_oe_drop = True
        return saw_oe_hi and saw_oe_drop

    watcher = cocotb.start_soon(watch_oe_turnaround())
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CMD, (1 << 12) | (1 << 7) | (1 << 5) | 3)
    assert await watcher, "PHY OE Turnaround did not drive then drop to Hi-Z"

    # 5b: Cross-lane Ganging (Lane 0 master, Lane 1 slave start together)
    await spi.wr_reg(REG_XBAR_UIO_BASE + 0, 0)  # uio[0] = lane 0
    await spi.wr_reg(REG_XBAR_UIO_BASE + 1, 1)  # uio[1] = lane 1
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CFG0, 0x8000_0000)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_DPLL_IM, (4 << 16) | 1)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_TX_DATA, 0xAA)
    await spi.wr_reg(REG_PHY_BASE + 0x10 + PHY_OFF_CFG0, 0x8000_2000)  # gang_en=1, gang_sel=0
    await spi.wr_reg(REG_PHY_BASE + 0x10 + PHY_OFF_TX_DATA, 0x55)

    async def watch_ganging():
        same_start_ok = False
        for _ in range(600):
            await RisingEdge(dut.clk)
            oe = int(dut.uio_oe.value)
            if (oe & 1) and ((oe >> 1) & 1):
                same_start_ok = True
        return same_start_ok

    watcher = cocotb.start_soon(watch_ganging())
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 7)
    assert await watcher, "PHY cross-lane ganging did not start Lane 0 & Lane 1 together"

    # 5c: Hardware TX-vs-RX Collision / Arbitration Loss Detector (CAN / I2C)
    await spi.wr_reg(REG_XBAR_UIO_BASE + 0, 0)
    await spi.wr_reg(REG_XBAR_PHY_RX_BASE + 0, 0)  # lane 0 rx from uio[0]
    dut.uio_in.value = 0x00  # External master holds bus dominant (0)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CFG0, 0x8008_0400)  # arb_en=1, rx_sync_bypass=1
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_IM, (4 << 16) | 1)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_DPLL_PH, (0 << 24) | (1 << 16) | 2)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_TX_DATA, 0xFF)
    await spi.wr_reg(REG_PHY_BASE + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 7)
    await ClockCycles(dut.clk, 25)
    sts = await spi.rd_reg(REG_PHY_BASE + PHY_OFF_STATUS)
    assert (sts >> 6) & 1 == 1, "PHY collision detector did not assert ARB_LOST"
    assert (int(dut.uio_oe.value) & 1) == 0, "PHY collision detector did not release OE to Hi-Z"

    # 5d: Pre-Stuff CAN Stuffing (N=5, payload 0xFC -> 1 stuffed 0 bit, pre-stuff CRC15)
    await spi.wr_reg(REG_XBAR_UIO_BASE + 0, 0)
    cfg0 = (1 << 31) | (14 << 24) | (1 << 20) | (5 << 4) | (1 << 3)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CFG0, cfg0)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_DPLL_IM, (6 << 16) | 1)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CRC_POLY, 0x0000_4599)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CRC_INIT, 0x0)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_TX_DATA, 0x0000_00FC)

    async def watch_can_stuff():
        tx_active_clks = 0
        for _ in range(700):
            await RisingEdge(dut.clk)
            if int(dut.uio_oe.value) & 1:
                tx_active_clks += 1
        return tx_active_clks

    watcher = cocotb.start_soon(watch_can_stuff())
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CMD, (1 << 12) | (1 << 9) | (1 << 7) | (1 << 5) | 7)
    tx_active_clks = await watcher
    crc_got = await spi.rd_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CRC_STATE)
    crc_exp = ref_crc_calc(0x0000_00FC, 8, 0x0000_4599, 0x0, 0x0, 15, 0, 0)
    assert tx_active_clks >= 52, f"CAN N=5 did not insert stuffed bit (tx_clks={tx_active_clks})"
    assert crc_got == crc_exp, f"CAN pre-stuff CRC15 mismatch: got={crc_got:#06x} exp={crc_exp:#06x}"

    # 5e: USB SE0 & 10BASE-T Manchester
    await spi.wr_reg(REG_XBAR_UIO_BASE + 0, 0)  # primary
    await spi.wr_reg(REG_XBAR_UIO_BASE + 1, 4)  # secondary/diff
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CFG0, 0x8000_1003)  # DIFF + se0_force
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 3)
    await ClockCycles(dut.clk, 10)
    uio_out = int(dut.uio_out.value)
    uio_oe = int(dut.uio_oe.value)
    assert (uio_out & 0b11) == 0 and (uio_oe & 0b11) == 0b11, "USB SE0 did not drive D+/D- low"

    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CFG0, 0x8000_0002)  # Manchester
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_DPLL_IM, (6 << 16) | 1)
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_TX_DATA, 0x0000_00AA)

    async def watch_manchester():
        prev_o = (int(dut.uio_out.value) & 1) if dut.uio_out.value.is_resolvable else 0
        toggles = 0
        for _ in range(650):
            await RisingEdge(dut.clk)
            if int(dut.uio_oe.value) & 1:
                cur_o = int(dut.uio_out.value) & 1
                if cur_o != prev_o:
                    toggles += 1
                    prev_o = cur_o
        return toggles

    watcher = cocotb.start_soon(watch_manchester())
    await spi.wr_reg(REG_PHY_BASE + 0x00 + PHY_OFF_CMD, (1 << 12) | (1 << 7) | 7)
    toggles = await watcher
    assert toggles >= 7, f"10BASE-T Manchester generated too few transitions (toggles={toggles})"


@cocotb.test()
async def test_mitm_and_fault_injection(dut):
    spi = await reset_dut(dut)

    # Map MitM output (src=12) to uo_out[3] (idx 1)
    await spi.wr_reg(REG_XBAR_UO_BASE + 1, 12)
    # Match 8-bit pattern 0xA5 (mask 0xFF), action = BIT_FLIP (1), act_unit=1 (sample strobes), len=1
    await spi.wr_reg(REG_MITM_LEN_DELAY, (1 << 16) | 7)
    await spi.wr_reg(REG_MITM_PATTERN, 0x0000_00A5)
    await spi.wr_reg(REG_MITM_MASK, 0x0000_00FF)
    await spi.wr_reg(REG_MITM_CTRL, (1 << 21) | (1 << 18) | (1 << 14) | (10 << 9) | (9 << 4) | 0x7)

    pat_stream = 0x0000_00A5
    spi.set_ui_bit(5, 0)
    for k in range(7, -1, -1):
        spi.set_ui_bit(4, (pat_stream >> k) & 1)
        await ClockCycles(dut.clk, 2)
        spi.set_ui_bit(5, 1)
        await ClockCycles(dut.clk, 2)
        spi.set_ui_bit(5, 0)
        await ClockCycles(dut.clk, 2)

    assert ((int(dut.uo_out.value) >> 3) & 1) == 0, "MitM BIT_FLIP did not invert matched bit (1->0)"
    sts = await spi.rd_reg(REG_MITM_STATUS)
    assert (sts & 1) == 1, "MitM status did not latch triggered=1"
    assert ((sts >> 8) & 0xFF) == 1, f"MitM trig_count expected 1, got {(sts >> 8) & 0xFF}"

    # Runt glitch injection (5 sys clocks inverted pulse)
    spi.set_ui_bit(4, 0)
    await spi.wr_reg(REG_MITM_LEN_DELAY, (5 << 16) | 3)
    await spi.wr_reg(REG_MITM_PATTERN, 0x0000_000F)
    await spi.wr_reg(REG_MITM_MASK, 0x0000_000F)
    # action=4 (GLITCH), action_unit=0 (sys clocks), rearm=1, clr_trig=1
    await spi.wr_reg(REG_MITM_CTRL, (1 << 23) | (4 << 18) | (1 << 14) | (10 << 9) | (9 << 4) | 0xF)
    spi.set_ui_bit(4, 1)
    glitch_clks = 0
    for _ in range(4):
        await RisingEdge(dut.clk)
        spi.set_ui_bit(5, 1)
        await RisingEdge(dut.clk)
        spi.set_ui_bit(5, 0)
    for _ in range(10):
        await RisingEdge(dut.clk)
        if ((int(dut.uo_out.value) >> 3) & 1) == 0:
            glitch_clks += 1
    assert 4 <= glitch_clks <= 6, f"MitM glitch pulse width out of range (got {glitch_clks})"


@cocotb.test()
async def test_rle_trace_capture_and_replay(dut):
    spi = await reset_dut(dut)

    # Capture proto_in[7:0] (uio_in) in 8ch x 8b mode
    await spi.wr_reg(REG_TRACE_CTRL, 0x0000_0040)  # clr_status
    await spi.wr_reg(REG_TRACE_CTRL, 0x0000_0001)  # cap_en=1, immediate
    await ClockCycles(dut.clk, 2)
    dut.uio_in.value = 0xAA
    await ClockCycles(dut.clk, 10)
    dut.uio_in.value = 0x55
    await ClockCycles(dut.clk, 7)
    dut.uio_in.value = 0x3C
    await ClockCycles(dut.clk, 5)
    dut.uio_in.value = 0x00

    # Pause & stop capture
    await spi.wr_reg(REG_TRACE_CTRL, 0x0000_0100)
    entry_cnt = await spi.rd_reg(REG_TRACE_ENTRY_CNT)
    assert entry_cnt >= 2, f"RLE capture expected >=2 entries, got {entry_cnt}"
    entry0 = await spi.rd_trace(0x000)
    assert (entry0 >> 8) in (0xAA, 0x00), f"RLE entry 0 unexpected: {entry0:#06x}"

    # Replay Fuzzer: write 2 custom RLE entries and replay onto uio_out[2]
    await spi.wr_reg(REG_XBAR_UIO_BASE + 2, 15)  # replay_out[2]
    await spi.wr_trace(0x010, (0x04 << 8) | 6)
    await spi.wr_trace(0x011, (0x00 << 8) | 6)
    await spi.wr_reg(REG_TRACE_RANGE, (0x011 << 16) | 0x010)
    await spi.wr_reg(REG_TRACE_CTRL, (1 << 9) | (1 << 5) | (1 << 4))

    saw_hi = False
    saw_lo = False
    for _ in range(40):
        await RisingEdge(dut.clk)
        oe = (int(dut.uio_oe.value) >> 2) & 1
        out = (int(dut.uio_out.value) >> 2) & 1
        if oe and out:
            saw_hi = True
        if oe and not out and saw_hi:
            saw_lo = True
    assert saw_hi and saw_lo, "RLE replay did not toggle uio_out[2]"
