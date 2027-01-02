# SPDX-FileCopyrightText: © 2026 Kevin Su
# SPDX-License-Identifier: Apache-2.0

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

DEPTH = 1024
FULL_MASK = 0xFFFF


async def setup_dut(dut):
    """Start clock and initialize all SRAM inputs to idle on a falling edge."""
    clock = Clock(dut.clk, 16, unit="ns")
    cocotb.start_soon(clock.start())

    dut.en.value = 0
    dut.we.value = 0
    dut.re.value = 0
    dut.addr.value = 0
    dut.bm.value = 0
    dut.din.value = 0
    await FallingEdge(dut.clk)


async def sram_write(dut, addr, data, bm=FULL_MASK):
    """Drive a synchronous write sampled on the next rising edge."""
    dut.en.value = 1
    dut.we.value = 1
    dut.re.value = 0
    dut.addr.value = addr
    dut.bm.value = bm
    dut.din.value = data
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.en.value = 0
    dut.we.value = 0


async def sram_read(dut, addr):
    """Drive a synchronous read and return dout after the clock edge settles."""
    dut.en.value = 1
    dut.we.value = 0
    dut.re.value = 1
    dut.addr.value = addr
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    val = int(dut.dout.value)
    dut.en.value = 0
    dut.re.value = 0
    return val


async def sram_write_read(dut, addr, data, bm=FULL_MASK):
    """Drive simultaneous we=1 and re=1 and return dout after the clock edge."""
    dut.en.value = 1
    dut.we.value = 1
    dut.re.value = 1
    dut.addr.value = addr
    dut.bm.value = bm
    dut.din.value = data
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    val = int(dut.dout.value)
    dut.en.value = 0
    dut.we.value = 0
    dut.re.value = 0
    return val

async def sram_write_read_no_en(dut, addr, data, bm=FULL_MASK):
    """Drive simultaneous en=0, we=1, and re=1 and return dout after the clock edge."""
    dut.en.value = 0
    dut.we.value = 1
    dut.re.value = 1
    dut.addr.value = addr
    dut.bm.value = bm
    dut.din.value = data
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    val = int(dut.dout.value)
    dut.en.value = 0
    dut.we.value = 0
    dut.re.value = 0
    return val

async def sram_en(dut, addr, data, bm=FULL_MASK):
    """Drive simultaneous en=1 and return dout after the clock edge."""
    dut.en.value = 1
    dut.we.value = 0
    dut.re.value = 0
    dut.addr.value = addr
    dut.bm.value = bm
    dut.din.value = data
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    val = int(dut.dout.value)
    dut.en.value = 0
    dut.we.value = 0
    dut.re.value = 0
    return val

@cocotb.test()
async def test_basic_write_read(dut):
    """Write and read boundary and interior addresses with full 32-bit mask."""
    await setup_dut(dut)

    vectors = [
        (0x000, 0xBEEF),
        (0x001, 0x1234),
        (0x155, 0xAAAA),
        (0x200, 0x0000),
        (0x2AA, 0xFFFF),
        (0x3FE, 0x0123),
        (DEPTH - 1, 0xBABE),
    ]

    for addr, data in vectors:
        await sram_write(dut, addr, data)

    for addr, expected in vectors:
        got = await sram_read(dut, addr)
        assert got == expected, f"addr={addr:#05x}: got={got:#06x} exp={expected:#06x}"


@cocotb.test()
async def test_bit_mask_write(dut):
    """Verify byte, nibble, single-bit, and zero-mask writes preserve unmasked bits."""
    await setup_dut(dut)

    addr = 0x042
    await sram_write(dut, addr, 0x3344, bm=FULL_MASK)
    assert await sram_read(dut, addr) == 0x3344

    # Byte 2 update
    await sram_write(dut, addr, 0xFFAA, bm=0x00FF)
    assert await sram_read(dut, addr) == 0x33AA

    # Alternating nibbles
    await sram_write(dut, addr, 0xBEEF, bm=0x0F0F)
    assert await sram_read(dut, addr) == 0x3EAF

    # Single-bit set and clear
    await sram_write(dut, addr, 0xFFFF, bm=1 << 15)
    assert await sram_read(dut, addr) == 0x3EAF
    await sram_write(dut, addr, 0x0000, bm=1 << 0)
    assert await sram_read(dut, addr) == 0x3EAE

    # Zero mask must leave memory untouched
    await sram_write(dut, addr, 0xAAAA, bm=0x0000)
    assert await sram_read(dut, addr) == 0x3EAE


@cocotb.test()
async def test_enable_and_read_enable_gating(dut):
    """Verify en=0 ignores accesses and re=0 holds the previous dout value."""
    await setup_dut(dut)

    await sram_write(dut, 0x010, 0xAAAA)
    await sram_write(dut, 0x011, 0x2222)

    assert await sram_read(dut, 0x010) == 0x0xAAAA

    # en=0 with we=1 and re=1 must neither write memory nor update dout
    assert await sram_write_read_no_en(dut, 0x010, 0xDEAD, bm=FULL_MASK) == 0xAAAA

    # en=1, we=0, re=0 must hold previous dout
    assert await sram_en(dut, 0x011, 0x0000, bm=FULL_MASK) == 0xAAAA

    # Write to 0x011 with re=0 updates memory without changing dout
    await sram_write(dut, 0x011, 0xCCCC)
    assert int(dut.dout.value) == 0xAAAA

    # Confirm 0x010 was untouched and 0x011 holds new value
    assert await sram_read(dut, 0x010) == 0xAAAA
    assert await sram_read(dut, 0x011) == 0xCCCC


@cocotb.test()
async def test_simultaneous_read_write(dut):
    """Verify behavioral wrapper returns masked write-through data when re=1 and we=1."""
    await setup_dut(dut)

    addr = 0x123
    await sram_write(dut, addr, 0x0F0F)
    got_wr = await sram_write_read(dut, addr, 0xA5A5, bm=0xF0F0)
    expected = (0x0F0F & ~0xF0F0) | (0xA5A5 & 0xF0F0)
    assert got_wr == expected, f"got={got_wr:#06x} exp={expected:#06x}"
    assert await sram_read(dut, addr) == expected


@cocotb.test()
async def test_randomized_masked_accesses(dut):
    """Check randomized full/partial writes and reads against a reference model."""
    await setup_dut(dut)
    rng = random.Random(2026)

    # Seed a representative set of addresses spanning the full 10-bit space
    addrs = sorted({0x000, 0x001, 0x3FE, 0x3FF} | {rng.randrange(DEPTH) for _ in range(32)})
    model = {}
    for addr in addrs:
        val = rng.getrandbits(16)
        model[addr] = val
        await sram_write(dut, addr, val, bm=FULL_MASK)

    for _ in range(250):
        addr = rng.choice(addrs)
        op = rng.random()
        if op < 0.45:
            data = rng.getrandbits(16)
            bm = rng.getrandbits(16) if rng.random() < 0.7 else FULL_MASK
            model[addr] = (model[addr] & ~bm) | (data & bm)
            await sram_write(dut, addr, data, bm=bm)
        elif op < 0.85:
            got = await sram_read(dut, addr)
            exp = model[addr]
            assert got == exp, f"addr={addr:#05x}: got={got:#06x} exp={exp:#06x}"
        else:
            data = rng.getrandbits(16)
            bm = rng.getrandbits(16)
            model[addr] = (model[addr] & ~bm) | (data & bm)
            got = await sram_write_read(dut, addr, data, bm=bm)
            exp = model[addr]
            assert got == exp, f"rw addr={addr:#05x}: got={got:#06x} exp={exp:#06x}"
