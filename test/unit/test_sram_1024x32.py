# SPDX-FileCopyrightText: © 2026 Kevin Su
# SPDX-License-Identifier: Apache-2.0

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

DEPTH = 1024
FULL_MASK = 0xFFFF_FFFF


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
        (0x000, 0xDEAD_BEEF),
        (0x001, 0x1234_5678),
        (0x155, 0xAAAA_5555),
        (0x200, 0x0000_0000),
        (0x2AA, 0xFFFF_FFFF),
        (0x3FE, 0x0123_4567),
        (DEPTH - 1, 0xCAFE_BABE),
    ]

    for addr, data in vectors:
        await sram_write(dut, addr, data)

    for addr, expected in vectors:
        got = await sram_read(dut, addr)
        assert got == expected, f"addr={addr:#05x}: got={got:#010x} exp={expected:#010x}"


@cocotb.test()
async def test_bit_mask_write(dut):
    """Verify byte, nibble, single-bit, and zero-mask writes preserve unmasked bits."""
    await setup_dut(dut)

    addr = 0x042
    await sram_write(dut, addr, 0x1122_3344, bm=FULL_MASK)
    assert await sram_read(dut, addr) == 0x1122_3344

    # Byte 2 update
    await sram_write(dut, addr, 0xFFAA_FFFF, bm=0x00FF_0000)
    assert await sram_read(dut, addr) == 0x11AA_3344

    # Alternating nibbles
    await sram_write(dut, addr, 0xDEAD_BEEF, bm=0x0F0F_0F0F)
    assert await sram_read(dut, addr) == 0x1EAD_3E4F

    # Single-bit set and clear
    await sram_write(dut, addr, 0xFFFF_FFFF, bm=1 << 31)
    assert await sram_read(dut, addr) == 0x9EAD_3E4F
    await sram_write(dut, addr, 0x0000_0000, bm=1 << 0)
    assert await sram_read(dut, addr) == 0x9EAD_3E4E

    # Zero mask must leave memory untouched
    await sram_write(dut, addr, 0x5555_AAAA, bm=0x0000_0000)
    assert await sram_read(dut, addr) == 0x9EAD_3E4E


@cocotb.test()
async def test_enable_and_read_enable_gating(dut):
    """Verify en=0 ignores accesses and re=0 holds the previous dout value."""
    await setup_dut(dut)

    await sram_write(dut, 0x010, 0xAAAA_1111)
    await sram_write(dut, 0x011, 0xBBBB_2222)

    assert await sram_read(dut, 0x010) == 0xAAAA_1111

    # en=0 with we=1 and re=1 must neither write memory nor update dout
    assert await sram_write_read_no_en(dut, 0x010, 0xBAD0_DEAD, bm=FULL_MASK) == 0xAAAA_1111

    # en=1, we=0, re=0 must hold previous dout
    assert await sram_en(dut, 0x011, 0x0000_0000, bm=FULL_MASK) == 0xAAAA_1111

    # Write to 0x011 with re=0 updates memory without changing dout
    await sram_write(dut, 0x011, 0xCCCC_3333)
    assert int(dut.dout.value) == 0xAAAA_1111

    # Confirm 0x010 was untouched and 0x011 holds new value
    assert await sram_read(dut, 0x010) == 0xAAAA_1111
    assert await sram_read(dut, 0x011) == 0xCCCC_3333


@cocotb.test()
async def test_simultaneous_read_write(dut):
    """Verify behavioral wrapper returns masked write-through data when re=1 and we=1."""
    await setup_dut(dut)

    addr = 0x123
    await sram_write(dut, addr, 0x0F0F_0F0F)
    got_wr = await sram_write_read(dut, addr, 0xA5A5_5A5A, bm=0xF0F0_F0F0)
    expected = (0x0F0F_0F0F & ~0xF0F0_F0F0) | (0xA5A5_5A5A & 0xF0F0_F0F0)
    assert got_wr == expected, f"got={got_wr:#010x} exp={expected:#010x}"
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
        val = rng.getrandbits(32)
        model[addr] = val
        await sram_write(dut, addr, val, bm=FULL_MASK)

    for _ in range(250):
        addr = rng.choice(addrs)
        op = rng.random()
        if op < 0.45:
            data = rng.getrandbits(32)
            bm = rng.getrandbits(32) if rng.random() < 0.7 else FULL_MASK
            model[addr] = (model[addr] & ~bm) | (data & bm)
            await sram_write(dut, addr, data, bm=bm)
        elif op < 0.85:
            got = await sram_read(dut, addr)
            exp = model[addr]
            assert got == exp, f"addr={addr:#05x}: got={got:#010x} exp={exp:#010x}"
        else:
            data = rng.getrandbits(32)
            bm = rng.getrandbits(32)
            model[addr] = (model[addr] & ~bm) | (data & bm)
            got = await sram_write_read(dut, addr, data, bm=bm)
            exp = model[addr]
            assert got == exp, f"rw addr={addr:#05x}: got={got:#010x} exp={exp:#010x}"
