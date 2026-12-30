<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This ASIC implements the Protocol Emulator architecture described in [Architecture_Spec.md](Architecture_Spec.md), targeting Tiny Tapeout IHP 130nm SG13CMOS5L (`8×4` tiles, `60 MHz` system clock).

It separates deterministic protocol control from full-rate physical-layer bit timing using three planes:

1. **Control Plane (`barrel_core.sv` + `RM_IHPSG13_1P_1024x32`):** A 4-thread barrel-processed 4-stage pipeline (`Fetch -> Decode -> Execute/Pin -> Writeback`) running strict round-robin (`T0 -> T1 -> T2 -> T3`). Zero pipeline hazards, `15 MHz` per thread, shared `1024×32` program/scratchpad SRAM, per-thread TX/RX FIFOs, call stack, and hardware event scheduler (`WAIT_PIN_EDGE`, `WAIT_TIMESTAMP`, `WAIT_FIFO`, `WAIT_PHY_EVENT`).
2. **Data / PHY Plane (`phy_fabric.sv`, `phy_lane.sv`):** Four `60 MHz` streaming lanes providing:
   - Programmable `1..32`-bit shifting with automatic `OE` turnaround (`keep`, `Hi-Z K clks`, `switch to RX`, `open-drain`)
   - Cross-lane clock/strobe/start ganging
   - Pre-stuff / post-destuff generic `1..32`-bit CRC/LFSR (MSB-first or LSB-first reflected, optional auto-append)
   - Line coding (NRZ, NRZI, Manchester/10BASE-T, Differential + SE0 force) and run-length stuffing/destuffing (CAN $N=5$, USB $N=6$) with bypass control
   - Fractional edge-tracking DPLL with programmable modulus (exact integer division for 10BASE-T, USB LS, and CAN)
   - Hardware TX-vs-RX collision / arbitration-loss detector
3. **Reverse-Engineering Plane (`mitm_trigger.sv`, `rle_trace_engine.sv` + `RM_IHPSG13_1P_1024x16`):** An inline MitM pattern trigger/fault-injector (bit flip, force 0/1, cycle-exact runt glitch, payload substitute) and a `1024×16` RLE logic-analyzer capture/replay ring buffer (`8ch×8b` or `4ch×12b`).

### Pinout

- `ui_in[0]`: `HOST_SCLK` (Host SPI Mode 0 clock)
- `ui_in[1]`: `HOST_CS_N` (Host SPI chip select, active low)
- `ui_in[2]`: `HOST_MOSI` (Host SPI MOSI)
- `uo_out[0]`: `HOST_MISO` (Host SPI MISO)
- `uo_out[1]`: `HOST_IRQ` (Active-high aggregated interrupt output)
- `ui_in[7:3]`, `uo_out[7:2]`, `uio[7:0]`: 19 protocol I/O pins routed through `io_crossbar.sv`

## How to test

Run the self-checking SystemVerilog testbench with Icarus Verilog:

```sh
iverilog -g2012 -Isrc -o test/tb_sv.vvp \
  src/proto_emu_pkg.sv src/sram_wrappers.sv src/host_spi_ctrl.sv \
  src/barrel_core.sv src/phy_lane.sv src/phy_fabric.sv \
  src/mitm_trigger.sv src/rle_trace_engine.sv src/io_crossbar.sv \
  src/proto_emu_top.sv src/project.v test/tb_sv.sv
vvp test/tb_sv.vvp
```

For ASIC synthesis/hardening with IHP SG13CMOS5L SRAM macros, define `USE_IHP_SRAM` so `src/sram_wrappers.sv` binds `RM_IHPSG13_1P_1024x32_c2_bm_bist` and `RM_IHPSG13_1P_1024x16_c2_bm_bist`.

## External hardware

- RP2350 host controller (Tiny Tapeout demo board) connected over SPI for bootloading programs, configuring registers, streaming FIFOs, and reading trace captures.
- Optional protocol Pmods as listed in `docs/Architecture_Spec.md` (I2C/PS/2 pull-ups, CAN transceiver, USB differential pull-up, 10BASE-T magnetics).
