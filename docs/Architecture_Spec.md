# Protocol Emulator ASIC Architecture Specification

**Target Platform:** Tiny Tapeout — IHP 130nm SG13CMOS5L (`8×4` tiles, `~1.0 mm²`, `~32k` logic cells)\
**Target Clock:** `60 MHz` (`16.67 ns` period; `~10 ns` pad/mux round-trip delay)\
**I/O Envelope:** 24 digital pins (`8 ui_in`, `8 uo_out`, `8 uio` bidirectional)\
**Design Philosophy:** Separate deterministic protocol control from 60 MHz physical-layer bit timing—without hardcoding any specific protocol.

---

## 1. Executive Summary

This architecture combines three complementary planes to achieve genuine post-silicon reprogrammability across legacy, debug, industrial, and high-speed protocols (including **UART, SPI, I2C, JTAG, SWD, PS/2, CAN 2.0A/B, Low-Speed USB, and 10BASE-T Ethernet**):

1. **Control Plane (4-Thread Barrel-Processed Core):** Four hardware threads share a single 4-stage pipeline interleaved strictly round-robin (`T0 -> T1 -> T2 -> T3`). Provides zero-hazard, cycle-exact real-time determinism at `15 MHz` per thread, backed by a single-port `1024×32` IHP SRAM macro.
2. **Data / PHY Plane (60 MHz Programmable Bitstream Transform Fabric):** 2–4 protocol-agnostic streaming lanes sitting between thread FIFOs and I/O pins. Handles full-rate `60 MHz` physical-layer operations—programmable CRC/LFSR, line coding (NRZ/NRZI/Manchester), $N$-bit stuffing, edge-tracking DPLL clock recovery, and cycle-exact `OE` turnaround.
3. **Reverse-Engineering Plane (Inline MitM & RLE Trace Engine):** A programmable bit-pattern trigger and a `1024×16` SRAM macro configured as an RLE capture/replay ring buffer, enabling live bus surgery (bit flips, CRC corruption, glitch injection), unknown-protocol sniffing, and timing-jitter fuzzing.

```text
                      +-----------------------------------------------+
                      |        RP2350 Host SPI Loader & Control       |
                      |   (Program SRAM, Config Regs, FIFOs, Reset)   |
                      +-----------------------+-----------------------+
                                              |
           +----------------------------------+----------------------------------+
           |                                  |                                  |
           v                                  v                                  v
+----------------------+        +---------------------------+        +------------------------+
|  Program/Data SRAM   |        |  4-Thread Barrel Core     |        |   Trace/Packet SRAM    |
| RM_IHPSG13_1P_1024x32|<------>| 4-Stage Pipeline (T0..T3) |<------>| RM_IHPSG13_1P_1024x16  |
|  (Single-Port, 1-cyc)|        |  Event Scheduler & FIFOs  |        |  (RLE Capture/Replay)  |
+----------------------+        +-------------+-------------+        +-----------+------------+
                                              |                                  |
                                              v                                  v
                                +---------------------------+        +------------------------+
                                | 60 MHz Programmable PHY   |        |  Inline MitM & Trigger |
                                | - 1..32b Shift + OE Turn. |        | - Bit-Pattern Matcher  |
                                | - Pre-Stuff Generic CRC   |<------>| - Bit Flip / Glitch    |
                                | - NRZ/NRZI/Manch + Stuff  |        | - CRC Corrupt / Drop   |
                                | - Edge-Tracking DPLL      |        +-----------+------------+
                                | - TX/RX Collision Detect  |                    |
                                +-------------+-------------+                    |
                                              |                                  |
                                              +----------------+-----------------+
                                                               |
                                                               v
                                              +--------------------------------+
                                              |      24-Pin I/O Crossbar       |
                                              |  (8 ui_in, 8 uo_out, 8 uio)    |
                                              +--------------------------------+
```

---

## 2. Subsystem 1: 4-Thread Barrel-Threaded Core (Control Plane)

Instead of replicating 4 independent PIO cores (duplicating ALUs, decoders, and instruction memories), four hardware threads share one 4-stage pipeline (`Fetch -> Decode -> Execute/Pin -> Writeback`) in strict round-robin order.

### Key Architectural Properties

* **Zero Pipeline Hazards:** Because no two instructions from the same thread are ever in the pipeline simultaneously, the core requires **no forwarding muxes, no hazard-detection unit, and no branch-prediction penalty**.
* **Natural Single-Port SRAM Fit:** IHP's single-port SRAM macros (`RM_IHPSG13_1P_*`) have synchronous 1-cycle read latency, which aligns directly with Stage 1 (`Fetch`) without stalls or multi-port arbitration.
* **Deep Program Space:** Backing all 4 threads with a shared `1024×32` SRAM macro removes the cramped 32-instruction ceiling of classic RP2040 PIO, allowing complex stateful protocols (USB `DATA0`/`DATA1` toggling, I2C target/controller, CAN framing, JTAG/SWD) to run concurrently.
* **Hardware Event Scheduler:** Threads can sleep with zero polling overhead using deterministic wait instructions:
  * `WAIT_PIN_EDGE` (rising, falling, or either edge on a selected pin)
  * `WAIT_TIMESTAMP` (cycle-accurate wake-up against a shared 60 MHz counter)
  * `WAIT_FIFO` (TX space available or RX word ready)
  * `WAIT_PHY_EVENT` (shift complete, `CRC_ZERO`, `ARB_LOST`, or MitM trigger hit)
* **Per-Thread Budget:** At `60 MHz` system clock, each thread executes 1 instruction every 4 clocks (`15 MHz`, `66.7 ns` per instruction).

---

## 3. Subsystem 2: 60 MHz Programmable Bitstream Fabric (PHY Plane)

At `15 MHz` per thread, pure software bit-banging cannot meet `10BASE-T` (`50 ns` Manchester half-bits—only 3 system clocks at `60 MHz`) or tight half-duplex turnarounds. The PHY fabric consists of **2–4 protocol-agnostic streaming lanes** operating at the full `60 MHz` clock.

### Core Streaming Blocks

1. **Generic LFSR / CRC Engine:** Runtime-configurable polynomial, bit width (up to 32-bit), initial value, input/output reflection, and final XOR. Natively covers USB CRC5/CRC16, Ethernet CRC32, CAN CRC15 (`0x4599`), SD CRC7, and SMBus PEC.
2. **Programmable Line Coder & Run-Length Stuffer:** Configurable encoding/decoding for NRZ, NRZI, Manchester/biphase, and differential pin pairs, plus automatic bit-stuffing/destuffing after $N$ identical bits ($N=6$ for USB, $N=5$ for CAN, disabled for UART/SPI/JTAG).
3. **Fractional Edge-Tracking DPLL:** Oversamples incoming pins at `60 MHz`, locks onto transitions (configurable hard/soft re-sync on rising, falling, or both edges), and generates a clean sample strobe at a programmable phase offset (e.g., 50% for UART/USB, \~80% for CAN).

### Four General-Purpose PHY Primitives

These four small, protocol-agnostic hooks unlock SWD, JTAG, PS/2, CAN, I2C, Dual/Quad SPI, USB, and 10BASE-T using the exact same hardware:

1. **Programmable Bit-Length Shifter (1–32 bits) + Automatic `OE` Turnaround:** Every shift command specifies a 5-bit length (`1..32`) and a 2-bit post-shift pin-direction action (keep driving, go Hi-Z for $K$ clocks, or enable RX). Handles **SWD** (3-bit ACK + 1-clock Hi-Z turnaround), **JTAG** (arbitrary IR/DR lengths), **PS/2** (11-bit frames), and **I2C** (9th-bit ACK turnaround).
2. **Cross-Lane Clock/Strobe Ganging:** Allows two adjacent PHY lanes to share one bit clock/strobe and start on the exact same cycle. Enables synchronized `TMS` + `TDI`/`TDO` shifting for **JTAG**, **Dual/Quad SPI**, and differential outputs for **USB / 10BASE-T**.
3. **Pre-Stuff / Post-Destuff CRC Tap + Stuff-Bypass Control:** Places the generic CRC engine *inside* the stuffer boundary (feeding unstuffed TX bits in, taking destuffed RX bits out) with a register bit to freeze/bypass stuffing on demand. Required for **CAN** (unstuffed CRC-15 + unstuffed delimiters/ACK/EOF) and **Low-Speed USB** (unstuffed CRC5/16 + unstuffed SYNC/EOP).
4. **Hardware TX-vs-RX Collision Detector:** During TX, compares `driven_bit` against `sampled_rx_pin` on every sample strobe. On mismatch (`TX=1`, `RX=0`), immediately forces the output recessive/Hi-Z in hardware and raises an `ARB_LOST` event to the owning thread. Solves **CAN bit-wise arbitration** and **I2C multi-master arbitration** identically.

---

## 4. Subsystem 3: Inline MitM, Fault-Injection & RLE Trace Engine

Designed to excel at hardware debugging, reverse engineering, and *"what else your architecture makes possible"*:

* **Inline Bus Surgery (MitM Mode):** Routes pins `IN -> Engine -> OUT` with deterministic low latency. A programmable **bit-pattern trigger/matcher** watches live traffic (SPI flash reads, I2C register writes, SWD debug sessions, CAN frames) and executes real-time actions:
  * Flip a specific target bit
  * Corrupt a CRC/checksum
  * Drop a byte or suppress an ACK
  * Inject a cycle-exact runt pulse/glitch or substitute a payload
* **On-Chip RLE Logic Analyzer & Fuzzer:** Uses the `1024×16` SRAM macro as a run-length-encoded (RLE) waveform capture and replay ring buffer. Captures unknown protocols for timing-histogram analysis on the RP2350 host, and replays mutated waveforms (e.g., sweeping UART baud drift or I2C clock-stretching durations) to fuzz target firmware.

---

## 5. Protocol Coverage Matrix

| Protocol | Pins & External Pmod | Practical Speed (`60 MHz` clk) | Control Plane (`15 MHz` Thread) vs. PHY Plane (`60 MHz`) |
| :--- | :--- | :--- | :--- |
| **UART** | 2 digital (`TX`, `RX`) | Up to `3–6 Mbps` | Thread manages FIFOs/framing; PHY DPLL handles oversampling |
| **SPI (Std/Dual/Quad)** | 4–6 digital | Up to `15–30 MHz` host; `~6–8 MHz` target | Thread manages CS/transactions; ganged PHY lanes shift data |
| **I2C** | 2 open-drain (`uio`) + pull-ups | `100 kHz`, `400 kHz`, `1 MHz` | Thread handles START/STOP/ACK; PHY handles `OE` turnaround & arbitration |
| **JTAG** | 4 digital (`TCK`, `TMS`, `TDI`, `TDO`) | `10–15 MHz` host; `~5–8 MHz` target | Thread drives TAP transitions; ganged PHY shifts arbitrary IR/DR lengths |
| **SWD** | 2 digital (`SWCLK`, `SWDIO` on `uio`) | `10–15 MHz` host; `~5–8 MHz` target | Thread handles header/ACK; PHY handles parity & 1-clock Hi-Z `OE` turnaround |
| **PS/2** | 2 open-drain (`uio`) + 5V level shifter | `10–16.7 kHz` (full spec) | Handled effortlessly in 1 barrel thread (3,600–6,000 sys clocks/bit) |
| **CAN 2.0A/B** | 2 digital + 3.3V CAN transceiver Pmod | Full `1 Mbps` (60 sys / 15 thread cyc/bit) | PHY handles $N=5$ stuffing, CRC-15, DPLL, arbitration; thread drives live ACK |
| **USB 1.1 Low-Speed** | 2 differential (`D+`, `D-`) + pull-up Pmod | Full `1.5 Mbps` (40× oversampling) | PHY handles NRZI, $N=6$ stuffing, CRC5/16, SE0, DPLL; thread handles PIDs/state |
| **10BASE-T Ethernet** | 2–4 digital + resistor/magnetics Pmod | Full `10 Mbps` (3 sys clocks/half-bit) | PHY handles Manchester, CRC32, DPLL; thread handles preamble/frame buffers |

---

## 6. Silicon Floorplan & Area Budget (IHP SG13CMOS5L)

Tiny Tapeout's IHP SG13CMOS5L flow provides **4 routing layers (Metal1–Metal4)**, with Metal4 shared with the vertical power grid and blocked over SRAM macros. All SRAM macros must be placed upright (`N` or `FS` orientation) to align with vertical PDN stripes.

| Block | Implementation | Est. Footprint / Cells | Role |
| :--- | :--- | :--- | :--- |
| **Program & Scratchpad SRAM** | `RM_IHPSG13_1P_1024x32` (`417 × 336 µm`) | `~14%` of die area | `1024 × 32`-bit shared instruction/data memory for all 4 threads |
| **Trace / Packet Buffer SRAM** | `RM_IHPSG13_1P_1024x16` (`237 × 336 µm`) | `~8%` of die area | RLE logic-analyzer capture, waveform replay, USB/Ethernet packet buffer |
| **4-Thread Barrel Core** | 1 ALU, 1 decoder, 4× regfiles, event scheduler | `~6k–8k` cells | Concurrent real-time protocol control plane |
| **Programmable PHY Fabric** | 2–4 streaming lanes (CRC, coder, stuffer, DPLL) | `~6k–8k` cells | Full-rate `60 MHz` physical-layer bitstream transforms |
| **MitM Trigger + Crossbar + Host** | Pattern matcher, glitch injector, SPI loader | `~3k–4k` cells | Inline bus surgery, 24-pin muxing, RP2350 bootloading |
| **Routing & CTS Headroom** | Open channels above/between upright SRAM halos | `~35–45%` free area | Prevents Metal2–Metal4 congestion and ensures `60 MHz` timing closure |

---

## 7. Pinout & Host Interface Strategy

Because Tiny Tapeout powers down the project when deselected (clearing SRAM and flip-flop state), the chip requires a fast, reliable bootloading interface driven by the demo board's RP2350:

* **Host SPI Interface (4–5 pins on `ui_in`/`uo_out`):** Dedicated `HOST_SCLK`, `HOST_CS_N`, `HOST_MOSI`, `HOST_MISO` (plus optional `HOST_IRQ`) for loading program SRAM, configuring PHY/MitM registers, streaming TX/RX FIFOs, and issuing soft resets.
* **Protocol I/O Lanes (remaining 19–20 pins):** All 8 `uio` bidirectional pins (essential for open-drain I2C/PS/2, half-duplex SWD, and differential USB) plus remaining `ui_in`/`uo_out` pins routed through a lightweight crossbar to the PHY lanes and MitM trigger.

---

## 8. Verification & Bring-Up Strategy

1. **Single-Source-of-Truth Generation:** Build RTL, assembler, register map, and documentation from a high-level generator (e.g., Hardcaml, Amaranth, Chisel, or Spade) to eliminate spec-vs-RTL drift.
2. **Formal Verification (`SymbiYosys`):**
   * Prove zero-jitter cycle determinism and strict non-interference between the 4 barrel threads.
   * Prove FIFO liveness and deadlock freedom.
   * Prove bit-exact equivalence of the programmable CRC/LFSR block against reference polynomials (CRC5, CRC15, CRC16, CRC32).
3. **Protocol-in-the-Loop Constrained-Random Simulation (`cocotb`):**
   * Compile real firmware for UART, SPI, I2C, JTAG, SWD, PS/2, CAN, USB LS, and 10BASE-T.
   * Bootload the compiled binaries into RTL over the simulated RP2350 SPI host.
   * Communicate against independent protocol Bus Functional Models (BFMs) while injecting `$\pm 100$` to `$\pm 500$` ppm clock drift, random noise glitches, and back-to-back stress bursts.
4. **Gate-Level Simulation & Early PDN Validation:** Run an empty-skeleton LibreLane build with both upright SRAM macros early to lock PDN stripes and DRC cleanliness before full RTL integration, then run post-PnR gate-level simulations to verify `60 MHz` timing closure with realistic pad/mux delays.