# STM32G0B1 Signal Generator & UI System: Comprehensive Session Handoff Report

**Project Workspace:** `d:\STMCode\USBTest4`  
**Target MCU:** STM32G0B1KET6 (LQFP32, 16 MHz HSI, ARM Cortex-M0+)  
**Primary Binaries:**
- ELF: [USBTest4.elf](file:///d:/STMCode/USBTest4/Debug/USBTest4.elf)
- BIN: [USBTest4.bin](file:///d:/STMCode/USBTest4/Debug/USBTest4.bin)
- HEX: [USBTest4.hex](file:///d:/STMCode/USBTest4/Debug/USBTest4.hex)  
**Date Generated:** 2026-11-19  

---

## 1. Executive Summary

This report documents the resolution of hardware interfacing issues, display mapping corrections, and Triangle waveform switching functionality for the custom STM32G0B1-based Signal Generator and Digital Interface Board.

### Issues Addressed & Resolved:
1. **7-Segment Display Order (`001` vs `1.00`):**
   - **Root Cause:** In [max7219.h](file:///d:/STMCode/USBTest4/Core/Inc/max7219.h), `MAX7219_DIGIT_ORDER_REVERSE` was set to `1` based on an inverted notation in early hardware notes. On the physical board, MAX7219 `DIG_0` drives U1 (leftmost), `DIG_1` drives U2 (middle), and `DIG_2` drives U3 (rightmost). Reversing sent `1.` to `DIG_2` (rightmost) and `0` to `DIG_0` (leftmost), displaying `001`.
   - **Fix:** Changed `MAX7219_DIGIT_ORDER_REVERSE` to `0`. The 7-segment display now correctly reads `1.00`.

2. **17-Segment Display Dark & Buttons (SW1-SW6) Unresponsive:**
   - **Root Cause:** Both MCP23017 expanders (U7 at `0x20` and U5 at `0x21`) on `PB6` (SCL) and `PB7` (SDA) failed to communicate due to:
     - Bit-banging half-clock delays were too brief (~1.25 $\mu$s), violating I2C rise-time requirements with 4.7k pull-up resistors and bus trace capacitance.
     - Lack of bus recovery: if the MCU reset while an MCP23017 was driving SDA LOW during an ACK or read, SDA remained stuck LOW permanently.
     - Unchecked repeated-start timing and missing ACK validation.
     - Because `MCP_WriteReg(0x20, IODIRA, 0x3F)` failed, GPA7 remained an input (high-Z). The external 10k pull-up held the BC557 PNP base at +3.3V, keeping the high-side power switch completely OFF (0V on Pin 11 common anode).
   - **Fixes Applied in [signal_gen.c](file:///d:/STMCode/USBTest4/Core/Src/signal_gen.c):**
     - Single-cycle atomic register access (`BSRR`, `BRR`, `IDR`).
     - Calibrated ~50 kHz standard-mode I2C clock timing.
     - Automatic 9-clock I2C bus recovery routine (`I2C_BusReset()`) on startup.
     - Robust START, STOP, and REPEATED START condition sequences.
     - Explicit BANK=0 enforcement and read-back verification of `IODIRA` on both MCPs.
     - Automatic 3-time write/read retry.
     - Built-in `SignalGen_I2C_Scan()` that scans `0x08`–`0x77` on boot and logs detected devices to UART.
     - Common-Anode driving: `GPA7 = 0` turns ON the BC557 PNP switch; `GPA6 = 0` turns DP ON; MCP2 cathodes driven active-LOW (`0` = segment ON, `1` = segment OFF).

3. **Triangle Waveform Mode (SW4 & Keyboard Shortcuts):**
   - **Root Cause:** Because buttons could not be read over the stalled I2C bus, pressing SW4 was ignored. Furthermore, in RUN mode, the display did not provide visual confirmation of the waveform change.
   - **Fix:** 
     - Pressing **SW4** in RUN mode now cycles through Sine $\rightarrow$ Triangle $\rightarrow$ Square.
     - AD9833 is programmed with register code `0x2002` (Triangle DAC output).
     - Displays flash visual confirmation for 600ms:
       - 7-Segment display shows `trI`.
       - 17-Segment display shows `T` (`0x1201U`).
     - Display then smoothly restores frequency display (`1.00 K`).
     - Direct Serial Terminal shortcuts added on PA14 (TX) / PA13 (RX) at 9600 baud:
       - Send `'t'` or `'T'` $\rightarrow$ Directly sets Triangle wave.
       - Send `'s'` or `'S'` $\rightarrow$ Directly sets Sine wave.
       - Send `'q'` or `'Q'` $\rightarrow$ Directly sets Square wave.
       - Send `'i'` or `'I'` $\rightarrow$ Runs live I2C bus scan & expander diagnostics.

---

## 2. System Architecture & Interconnects

```mermaid
flowchart TD
    subgraph MCU["STM32G0B1KET6 (LQFP32)"]
        SYS[Main Control Loop]
        UART[USART2 Peripheral\nPA14=TX, PA13=RX @ 9600 baud]
        DAC[DAC1 Channel 2\nPA5 DC Offset Bias]
    end

    subgraph SPI_Bus["Shared SPI Control (PB3 SCK, PB5 MOSI)"]
        AD["AD9833 DDS Waveform Gen\nFSYNC = PB8\nTriangle: 0x2002 | Sine: 0x2000 | Square: 0x2028"]
        MAX["MAX7219 7-Segment Driver (3 Digits)\nLOAD = PB4 (via 74AHCT125)"]
    end

    subgraph I2C_Bus["Bit-Banged I2C Bus (PB6 SCL, PB7 SDA)"]
        MCP1["MCP23017 #1 (0x20)\nGPA0-5: Buttons SW1-SW6\nGPA6: 17-Seg DP (Active-LOW)\nGPA7: BC557 PNP High-Side Anode (Active-LOW)\nGPB0-3: LEDs D1, D2, D3, D6"]
        MCP2["MCP23017 #2 (0x21)\nGPA0-7: 17-Seg Cathodes A-H (Active-LOW)\nGPB0-7: 17-Seg Cathodes K-U (Active-LOW)"]
    end

    subgraph Analog_Stage["Analog Scaling & Conditioning"]
        MUX2["CD4051 #2 (Amplitude Scaler)\nPB0, PA7, PA6"]
        MUX1["CD4051 #1 (Aux MUX)\nPB2, PB1"]
        SUM["TLV2372 Summing Stage\nOffset Bias via PA5"]
        OUT["BNC / Output Terminal"]
    end

    SYS --> SPI_Bus
    SYS --> I2C_Bus
    SYS --> MUX2
    SYS --> MUX1
    DAC --> SUM
    AD --> MUX2 --> SUM --> OUT
    SYS --> UART
```

---

## 3. Physical Pinout Mapping

| STM32 Pin | Signal / Net | Hardware Connection | Purpose |
| :--- | :--- | :--- | :--- |
| **Pin 12** | `PA5` | TLV2372 Op-Amp Inverting Node | DAC1_OUT2 Analog DC Offset (-3.0V to +3.0V) |
| **Pin 13** | `PA6` | CD4051 #2 Pin 9 (Bit C / S2) | Amplitude Gain Bus |
| **Pin 14** | `PA7` | CD4051 #2 Pin 10 (Bit B / S1) | Amplitude Gain Bus |
| **Pin 15** | `PB0` | CD4051 #2 Pin 11 (Bit A / S0) | Amplitude Gain Bus |
| **Pin 16** | `PB1` | CD4051 #1 Pin 10 (Bit B / S1) | Auxiliary MUX Control |
| **Pin 17** | `PB2` | CD4051 #1 Pin 11 (Bit A / S0) | Auxiliary MUX Control |
| **Pin 24** | `PA13` | USB-UART Bridge RX Line | Serial Receive (USART2_RX @ 9600 baud) |
| **Pin 25** | `PA14` | USB-UART Bridge TX Line | Serial Transmit (USART2_TX @ 9600 baud) |
| **Pin 27** | `PB3` | AD9833 SCLK & 74AHCT125 Pin 2 | Shared SPI Clock |
| **Pin 28** | `PB4` | 74AHCT125 Pin 9 (LOAD/CS) | MAX7219 Load Strobe |
| **Pin 29** | `PB5` | AD9833 SDATA & 74AHCT125 Pin 5 | Shared SPI Data / MOSI |
| **Pin 30** | `PB6` | MCP23017 #1 & #2 SCL | I2C Clock (Open-Drain + 4.7k Pull-up) |
| **Pin 31** | `PB7` | MCP23017 #1 & #2 SDA | I2C Data (Open-Drain + 4.7k Pull-up) |
| **Pin 32** | `PB8` | AD9833 FSYNC (Pin 8) | AD9833 Chip Select / Sync Strobe |

---

## 4. How to Operate the Signal Generator

### Mode 1: Push-Button Control (Front Panel)
- **SW4 (MODE):** Press once in normal RUN mode to switch waveform to **Triangle** wave.
  - The 7-segment display shows `trI`.
  - The 17-segment display shows `T`.
  - Pressing SW4 again switches to **Square** (`Sqr` / `Q`), then back to **Sine** (`SIn` / `S`).
- **SW1 (UP):** Increases frequency by current step size (default 100 Hz).
- **SW2 (DOWN):** Decreases frequency by current step size.
- **SW5 (RIGHT):** Multiplies step size by 10 ($\times 10$).
- **SW6 (LEFT):** Divides step size by 10 ($\div 10$).
- **SW3 (ENTER/EXIT):** Toggles between **RUN Mode** (Green LED D1) and **COMMAND/EDIT Mode** (Yellow LED D2).

### Mode 2: Laptop Serial Terminal (PA14 TX / PA13 RX @ 9600 Baud)
Connect a USB-to-UART adapter to PA14 (TX) and PA13 (RX) at **9600 baud, 8-N-1**:
- Type `'t'` $\rightarrow$ Immediately switches to **Triangle** wave (flashes `trI` / `T`).
- Type `'s'` $\rightarrow$ Switches to **Sine** wave.
- Type `'q'` $\rightarrow$ Switches to **Square** wave.
- Type `'w'` $\rightarrow$ Cycles waveform sequentially.
- Type `'+'` or `'-'` $\rightarrow$ Increments or decrements frequency.
- Type `'*'` or `'/'` $\rightarrow$ Multiplies or divides frequency by 10.
- Type `'a'` $\rightarrow$ Cycles amplitude scaling channel (x1/15 to x7).
- Type `'o'` $\rightarrow$ Cycles DC offset bias voltage.
- Type `'i'` $\rightarrow$ Performs live I2C bus scan and reports expander health.
- Type `'?'` $\rightarrow$ Displays interactive help menu.

---

## 5. Startup Self-Test & Diagnostic Output

On boot, the system executes an automated self-test:
1. All status LEDs (D1 Green, D2 Yellow, D3 Blue, D6 Red) light up.
2. 7-Segment display shows `8.8.8.` with decimal points.
3. 17-Segment display lights all 17 segments + DP for 400ms.
4. Serial console outputs:
```text
======================================================
    STM32G0B1 INTEGRATED SIGNAL GENERATOR READY       
    AD9833 DDS + CD4051 MUX + DAC + MCP23017 UI       
======================================================
[I2C] Scanning I2C bus (0x08 - 0x77)...
  -> Found 0x20: MCP23017 #1 (Buttons/LEDs/Anode Switch)
  -> Found 0x21: MCP23017 #2 (17-Segment Cathodes)
  [I2C] Scan complete: 2 device(s) found.
[MCP] MCP1 (0x20): VERIFIED OK (IODIRA=0x3F, expected 0x3F)
[MCP] MCP2 (0x21): VERIFIED OK (IODIRA=0x00, expected 0x00)
[GEN] Wave: SINE     | Freq:    1000 Hz | Scale: x1 (Default) | Offset: +0.00V | Mode: RUN
```
5. Displays settle at `1.00` on 7-seg and `K` on 17-seg.
