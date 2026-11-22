# STM32 Custom PCB Hardware Verification & Integrated System Suite

This document outlines the hardware bring-up methodology, peripheral configuration in **STM32CubeMX**, isolated unit-test firmware (Items 1 to 9), and the fully integrated system firmware (Item 10) for your custom signal generation and UI PCB.

---

## 1. System Architecture & Peripheral Pin Mapping Assumptions

To write complete, production-grade HAL code, the following standard pinout and peripheral mappings are established (adapt pin names in `main.h` if your schematic varies):

*   **SPI1 (MAX7219 7-Segment Controller):**
    *   `PA5`: SPI1_SCK
    *   `PA7`: SPI1_MOSI
    *   `PA4`: GPIO Output (`MAX7219_CS_Pin`)
*   **I2C1 (MCP23017 IO Expanders):**
    *   `PB6`: I2C1_SCL
    *   `PB7`: I2C1_SDA
    *   `MCP #1 Address`: `0x20` (7-bit) $\rightarrow$ `0x40` (8-bit HAL write address)
    *   `MCP #2 Address`: `0x21` (7-bit) $\rightarrow$ `0x42` (8-bit HAL write address)
*   **Interrupt Lines:**
    *   `PB0`: GPIO_EXTI0 (Connected to MCP #1 `INTA`/`INTB` or direct pushbuttons)
*   **DAC1 (DC Offset / Signal Generation):**
    *   `PA4` (if unshared) or `PA5` / `PA2`: Set as `DAC_OUT1` (Here configured on `PA4` / `DAC_CHANNEL_1`)
*   **TIM / PWM (Carrier / Audio / Trigger):**
    *   `TIM2_CH1` on `PA0` or `TIM3_CH1` on `PA6`
*   **CD4051 Analog Multiplexer Control:**
    *   `PC0`: `CD4051_A` (Bit 0)
    *   `PC1`: `CD4051_B` (Bit 1)
    *   `PC2`: `CD4051_C` (Bit 2)
    *   `PC3`: `CD4051_INH` (Active High Inhibit / Enable)
*   **ICL8038 Waveform Selection & Frequency Tuning:**
    *   `PC4`, `PC5`: Control lines for waveform select switch/relays (Sine, Triangle, Square)
    *   Analog current control / tuning pin driven via DAC Channel 2 or digital potentiometer.

---

## Unit Test 1: Signal Generator IC Alone (ICL8038)

### Hardware Setup in STM32CubeMX
1. Configure `PC4` and `PC5` as `GPIO_Output` (Push-Pull, No Pull, Low Speed). Label them `WAVE_SEL0_Pin` and `WAVE_SEL1_Pin`.
2. If your PCB uses an analog switch (e.g., CD4066 or DG408) to route the Sine (pin 2), Triangle (pin 3), or Square (pin 9) output of the ICL8038 to the output jack, assign the multiplexer select lines accordingly.
3. Configure `DAC1` (or a tuning PWM pin with RC filter) if frequency tuning is voltage-controlled.
4. Generate Code.

### Firmware Implementation
```c
/* Test 1: ICL8038 Standalone Waveform Select Test */
#include "main.h"

#define WAVE_SINE     0
#define WAVE_TRIANGLE 1
#define WAVE_SQUARE   2

void ICL8038_SetWaveform(uint8_t wave) {
    switch (wave) {
        case WAVE_SINE:
            HAL_GPIO_WritePin(GPIOC, WAVE_SEL0_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOC, WAVE_SEL1_Pin, GPIO_PIN_RESET);
            break;
        case WAVE_TRIANGLE:
            HAL_GPIO_WritePin(GPIOC, WAVE_SEL0_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOC, WAVE_SEL1_Pin, GPIO_PIN_RESET);
            break;
        case WAVE_SQUARE:
            HAL_GPIO_WritePin(GPIOC, WAVE_SEL0_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOC, WAVE_SEL1_Pin, GPIO_PIN_SET);
            break;
    }
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();

    while (1) {
        // Cycle waveforms every 5 seconds to verify signal outputs on oscilloscope
        ICL8038_SetWaveform(WAVE_SINE);
        HAL_Delay(5000);
        ICL8038_SetWaveform(WAVE_TRIANGLE);
        HAL_Delay(5000);
        ICL8038_SetWaveform(WAVE_SQUARE);
        HAL_Delay(5000);
    }
}
```

---

## Unit Test 2: 7-Segment Display Along with MAX7219 IC

### Hardware Setup in STM32CubeMX
1. Enable `SPI1` as **Transmit Only Master** (or Full-Duplex Master).
   * Data Size: 8 Bits (or 16 Bits).
   * MSB First.
   * Clock Polarity (CPOL): Low.
   * Clock Phase (CPHA): 1 Edge.
   * Prescaler: Set baud rate $\le 10 \text{ MHz}$ (MAX7219 supports up to $10 \text{ MHz}$).
2. Configure `PA4` as `GPIO_Output`, Label: `MAX7219_CS_Pin`. Set default to `GPIO_PIN_SET`.
3. Generate Code.

### Firmware Implementation
```c
/* Test 2: MAX7219 7-Segment Display SPI Driver Test */
#include "main.h"

extern SPI_HandleTypeDef hspi1;

#define MAX7219_REG_NOOP   0x00
#define MAX7219_REG_DIG0   0x01
#define MAX7219_REG_DIG1   0x02
#define MAX7219_REG_DIG2   0x03
#define MAX7219_REG_DIG3   0x04
#define MAX7219_REG_DECODE 0x09
#define MAX7219_REG_INTENS 0x0A
#define MAX7219_REG_SCAN   0x0B
#define MAX7219_REG_SHUTDN 0x0C
#define MAX7219_REG_TEST   0x0F

void MAX7219_Write(uint8_t reg, uint8_t data) {
    uint8_t packet[2] = {reg, data};
    HAL_GPIO_WritePin(GPIOA, MAX7219_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, packet, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, MAX7219_CS_Pin, GPIO_PIN_SET);
}

void MAX7219_Init(void) {
    MAX7219_Write(MAX7219_REG_TEST, 0x00);       // Normal operation
    MAX7219_Write(MAX7219_REG_SHUTDN, 0x01);     // Wakeup display
    MAX7219_Write(MAX7219_REG_DECODE, 0xFF);     // Code-B decode for digits 0-7
    MAX7219_Write(MAX7219_REG_SCAN, 0x02);       // Display 3 digits (Digit 0, 1, 2)
    MAX7219_Write(MAX7219_REG_INTENS, 0x08);     // Medium brightness
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();

    MAX7219_Init();

    uint16_t counter = 0;
    while (1) {
        // Display numbers from 000 to 999
        uint8_t d0 = counter % 10;
        uint8_t d1 = (counter / 10) % 10;
        uint8_t d2 = (counter / 100) % 10;

        MAX7219_Write(MAX7219_REG_DIG0, d0);
        MAX7219_Write(MAX7219_REG_DIG1, d1);
        MAX7219_Write(MAX7219_REG_DIG2, d2);

        counter = (counter + 1) % 1000;
        HAL_Delay(100);
    }
}
```

---

## Unit Test 3: 17-Segment Display Through MCP #1 and #2

### Hardware Setup in STM32CubeMX
1. Enable `I2C1` (Standard Mode $100 \text{ kHz}$ or Fast Mode $400 \text{ kHz}$).
2. Ensure pull-up resistors ($4.7\text{ k}\Omega$) are populated on SDA/SCL lines.
3. Generate Code.

### Firmware Implementation
*Note: A 17-segment alphanumeric display (16 segments + 1 decimal point or comma) requires 17 digital lines. MCP #1 Port A/B handles the lower 16 segments; MCP #2 drives the 17th segment.*

```c
/* Test 3: Dual MCP23017 Alphanumeric 17-Segment Driver */
#include "main.h"

extern I2C_HandleTypeDef hi2c1;

#define MCP1_ADDR (0x20 << 1)
#define MCP2_ADDR (0x21 << 1)

#define MCP_IODIRA   0x00
#define MCP_IODIRB   0x01
#define MCP_GPIOA    0x12
#define MCP_GPIOB    0x13

void MCP_WriteReg(uint16_t addr, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    HAL_I2C_Master_Transmit(&hi2c1, addr, buf, 2, HAL_MAX_DELAY);
}

void Display17Seg_Init(void) {
    // Configure all pins on MCP #1 as Outputs
    MCP_WriteReg(MCP1_ADDR, MCP_IODIRA, 0x00);
    MCP_WriteReg(MCP1_ADDR, MCP_IODIRB, 0x00);

    // Configure Port A on MCP #2 as Output
    MCP_WriteReg(MCP2_ADDR, MCP_IODIRA, 0x00);
}

void Display17Seg_Raw(uint32_t segment_mask) {
    // Segments 0-7 -> MCP1 Port A
    MCP_WriteReg(MCP1_ADDR, MCP_GPIOA, (uint8_t)(segment_mask & 0xFF));
    // Segments 8-15 -> MCP1 Port B
    MCP_WriteReg(MCP1_ADDR, MCP_GPIOB, (uint8_t)((segment_mask >> 8) & 0xFF));
    // Segment 16 (DP) -> MCP2 Port A bit 0
    MCP_WriteReg(MCP2_ADDR, MCP_GPIOA, (uint8_t)((segment_mask >> 16) & 0x01));
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();

    Display17Seg_Init();

    while (1) {
        // Cycle walking segments across all 17 lines
        for (int i = 0; i < 17; i++) {
            Display17Seg_Raw(1UL << i);
            HAL_Delay(200);
        }
    }
}
```

---

## Unit Test 4: Buttons Only Using MCP #1 and Interrupt

### Hardware Setup in STM32CubeMX
1. Configure `PB0` as `GPIO_EXTI0`:
   * Mode: External Interrupt Mode with Falling edge trigger detection.
   * Pull-up: Internal Pull-Up enabled (or rely on hardware pull-up).
2. Under **NVIC Settings**, enable `EXTI Line0 Interrupt`.
3. Configure `I2C1` as Master.
4. Generate Code.

### Firmware Implementation
```c
/* Test 4: MCP23017 Interrupt-Driven Button Input */
#include "main.h"

extern I2C_HandleTypeDef hi2c1;
#define MCP1_ADDR (0x20 << 1)

#define MCP_IODIRB   0x01
#define MCP_GPPUB    0x0D
#define MCP_GPINTENB 0x05
#define MCP_DEFVALB  0x07
#define MCP_INTCONB  0x09
#define MCP_INTCAPB  0x11
#define MCP_GPIOB    0x13

volatile uint8_t button_event = 0;
volatile uint8_t button_states = 0xFF;

void MCP_Buttons_Init(void) {
    uint8_t cfg[2];
    
    // Set Port B as inputs
    cfg[0] = MCP_IODIRB; cfg[1] = 0xFF;
    HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, cfg, 2, HAL_MAX_DELAY);
    
    // Enable Pull-ups on Port B
    cfg[0] = MCP_GPPUB; cfg[1] = 0xFF;
    HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, cfg, 2, HAL_MAX_DELAY);
    
    // Enable Interrupt-on-change on Port B
    cfg[0] = MCP_GPINTENB; cfg[1] = 0xFF;
    HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, cfg, 2, HAL_MAX_DELAY);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_0) {
        button_event = 1;
    }
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();

    MCP_Buttons_Init();

    while (1) {
        if (button_event) {
            button_event = 0;
            // Read INTCAPB to capture value and clear interrupt
            uint8_t reg = MCP_INTCAPB;
            HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, &reg, 1, HAL_MAX_DELAY);
            HAL_I2C_Master_Receive(&hi2c1, MCP1_ADDR, (uint8_t*)&button_states, 1, HAL_MAX_DELAY);

            // Active-low buttons: inverted logic
            uint8_t pressed = ~button_states;
            if (pressed & (1 << 0)) { /* SW1 Pressed */ }
            if (pressed & (1 << 1)) { /* SW2 Pressed */ }
            if (pressed & (1 << 2)) { /* SW3 Pressed */ }
        }
        HAL_Delay(10);
    }
}
```

---

## Unit Test 5: LEDs on MCP #1 Only

### Hardware Setup in STM32CubeMX
1. Configure `I2C1` in Master mode.
2. Connect MCP #1 Port A to diagnostic indicator LEDs (active low or active high).
3. Generate Code.

### Firmware Implementation
```c
/* Test 5: MCP #1 Diagnostic LED Chaser */
#include "main.h"

extern I2C_HandleTypeDef hi2c1;
#define MCP1_ADDR (0x20 << 1)

#define MCP_IODIRA 0x00
#define MCP_GPIOA  0x12

void MCP1_LED_Init(void) {
    uint8_t cfg[2] = {MCP_IODIRA, 0x00}; // All outputs
    HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, cfg, 2, HAL_MAX_DELAY);
}

void MCP1_SetLEDs(uint8_t mask) {
    uint8_t data[2] = {MCP_GPIOA, mask};
    HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, data, 2, HAL_MAX_DELAY);
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();

    MCP1_LED_Init();

    while (1) {
        for (int i = 0; i < 8; i++) {
            MCP1_SetLEDs(1 << i);
            HAL_Delay(150);
        }
    }
}
```

---

## Unit Test 6: PWM / DAC Signal Generation from STM32 DAC Alone

### Hardware Setup in STM32CubeMX
1. Configure `DAC1`:
   * Channel 1: `Connected to external pin only`.
   * Output Buffer: Enable.
   * Trigger: None (software mode) or Timer Trigger (for high-speed DMA).
2. Configure `TIM2` (Optional for PWM baseline):
   * Channel 1: PWM Generation CH1.
3. Generate Code.

### Firmware Implementation
```c
/* Test 6: STM32 DAC Triangle & DC Level Sweep Test */
#include "main.h"
#include <math.h>

extern DAC_HandleTypeDef hdac;

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DAC_Init();

    HAL_DAC_Start(&hdac, DAC_CHANNEL_1);

    uint32_t dac_val = 0;
    int8_t dir = 1;

    while (1) {
        // Output ramps from 0V to ~3.3V (12-bit: 0 to 4095)
        HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac_val);

        dac_val += (dir * 32);
        if (dac_val >= 4095) {
            dac_val = 4095;
            dir = -1;
        } else if (dac_val <= 0) {
            dac_val = 0;
            dir = 1;
        }
        HAL_Delay(1);
    }
}
```

---

## Unit Test 7: Button to 7-Segment and 17-Segment Controls Alone

### Hardware Setup in STM32CubeMX
1. Enable `SPI1` for MAX7219 7-Segment.
2. Enable `I2C1` for MCP #1 and MCP #2.
3. Configure `PB0` as EXTI input for MCP interrupts.
4. Generate Code.

### Firmware Implementation
```c
/* Test 7: Isolated Button UI Cycling Test */
#include "main.h"

extern SPI_HandleTypeDef hspi1;
extern I2C_HandleTypeDef hi2c1;

#define MCP1_ADDR (0x20 << 1)
#define MCP2_ADDR (0x21 << 1)

// Simple 17-segment alphanumeric font mapping for demo
static const uint16_t FONT_17SEG_ALPHA[] = {
    0x00F7, // 'A'
    0x128F, // 'B'
    0x0039, // 'C'
    0x120F, // 'D'
    0x0079  // 'E'
};

uint8_t count = 0;

void UI_UpdateDisplays(uint8_t val) {
    // Write 7-seg via MAX7219
    uint8_t packet[2];
    packet[0] = 0x01; packet[1] = val % 10;
    HAL_GPIO_WritePin(GPIOA, MAX7219_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, packet, 2, 50);
    HAL_GPIO_WritePin(GPIOA, MAX7219_CS_Pin, GPIO_PIN_SET);

    // Write 17-seg via MCP
    uint16_t glyph = FONT_17SEG_ALPHA[val % 5];
    uint8_t d1[2] = {0x12, (uint8_t)(glyph & 0xFF)};
    uint8_t d2[2] = {0x13, (uint8_t)((glyph >> 8) & 0xFF)};
    HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, d1, 2, 50);
    HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, d2, 2, 50);
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_I2C1_Init();

    while (1) {
        // Poll buttons on MCP #1 Port B
        uint8_t reg = 0x13;
        uint8_t pin_state = 0xFF;
        HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, &reg, 1, 50);
        HAL_I2C_Master_Receive(&hi2c1, MCP1_ADDR, &pin_state, 1, 50);

        if (!(pin_state & 0x01)) { // SW1 pressed: Increment
            count++;
            UI_UpdateDisplays(count);
            HAL_Delay(250); // Debounce
        }
        if (!(pin_state & 0x02)) { // SW2 pressed: Decrement
            if (count > 0) count--;
            UI_UpdateDisplays(count);
            HAL_Delay(250);
        }
    }
}
```

---

## Unit Test 8: Signal Generation and PWM/DAC DC Offset Addition Alone

### Hardware Setup in STM32CubeMX
1. Configure `DAC1` (Channel 1) on `PA4`.
2. Connect Op-Amp summing amplifier circuit:
   * Input 1: ICL8038 AC waveform output.
   * Input 2: STM32 DAC DC offset level.
3. Generate Code.

### Firmware Implementation
```c
/* Test 8: Fixed Stepped DC Offset Bias Test */
#include "main.h"

extern DAC_HandleTypeDef hdac;

// Translates a target voltage offset (-3.0V to +3.0V) to DAC units (0 to 4095)
// Assuming op-amp bias shift: DAC 0V -> -3.0V, DAC 1.65V -> 0.0V, DAC 3.3V -> +3.0V
uint32_t VoltageToDAC(float target_v) {
    if (target_v < -3.0f) target_v = -3.0f;
    if (target_v > 3.0f)  target_v = 3.0f;
    float normalized = (target_v + 3.0f) / 6.0f; // Scale to 0.0 - 1.0
    return (uint32_t)(normalized * 4095.0f);
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DAC_Init();

    HAL_DAC_Start(&hdac, DAC_CHANNEL_1);

    float offsets[] = {-3.0f, -1.5f, 0.0f, 1.5f, 3.0f};
    uint8_t idx = 0;

    while (1) {
        uint32_t dac_code = VoltageToDAC(offsets[idx]);
        HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac_code);
        
        idx = (idx + 1) % 5;
        HAL_Delay(4000); // Hold each offset level for 4 seconds for scope inspection
    }
}
```

---

## Unit Test 9: AC Signal Scaled Using CD4051 Scaling Mux Alone

### Hardware Setup in STM32CubeMX
1. Configure `PC0`, `PC1`, `PC2` as `GPIO_Output` (`CD4051_A`, `CD4051_B`, `CD4051_C`).
2. Configure `PC3` as `GPIO_Output` (`CD4051_INH`). Set to Low (enabled).
3. Connect the feedback resistor network of your output PGA/attenuator to the CD4051 I/O channels.
4. Generate Code.

### Firmware Implementation
```c
/* Test 9: CD4051 Analog Attenuator / Scaler Mux Stepper */
#include "main.h"

void CD4051_SetChannel(uint8_t ch) {
    ch &= 0x07; // Clamp to 0-7
    HAL_GPIO_WritePin(GPIOC, CD4051_A_Pin, (ch & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, CD4051_B_Pin, (ch & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, CD4051_C_Pin, (ch & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();

    // Enable multiplexer
    HAL_GPIO_WritePin(GPIOC, CD4051_INH_Pin, GPIO_PIN_RESET);

    while (1) {
        // Step through all 8 attenuation/gain factors (x1/15, x1/8, ..., x7)
        for (uint8_t step = 0; step < 8; step++) {
            CD4051_SetChannel(step);
            HAL_Delay(3000);
        }
    }
}
```

---

## 10. Fully Integrated Command Mode System

### System State Machine & Logic
* **Command Mode (Toggled via SW3):** When inactive, interrupts from `SW1`, `SW2`, and `SW_MODE` are ignored. Only `SW3` is listened to.
* **Modes (Cycled via SW_MODE):**
  1. `MODE_FREQ`: Displays `"F "` for 2 seconds. Frequency tuning (2 integer digits, 1 decimal digit). 17-segment shows `H` (Hz), `K` (kHz), or `M` (MHz).
  2. `MODE_SHAPE`: Displays `"S "` for 2 seconds. All displays together show waveform names: `SIN`, `TRI`, or `SQR`.
  3. `MODE_OFFSET`: Displays `"O "` for 2 seconds. Range: $-3.0\text{V}$ to $+3.0\text{V}$. 1st 7-seg displays ` ` or `-`, 2nd displays integer, 3rd displays decimal.
  4. `MODE_SCALE`: Displays `"X "` for 2 seconds. 8 discrete scale factors ($1/15$ through $7$).
* **Value Staging:** Adjustments made using `SW_UP` and `SW_DOWN` change working (staged) variables. Staged changes are **committed only when pressing `SW_MODE` to transition out of the mode**.

```c
/* ========================================================================= */
/* Test 10: Fully Integrated Signal Generator PCB Application                */
/* ========================================================================= */
#include "main.h"
#include <stdbool.h>

/* Peripheral Handles */
extern SPI_HandleTypeDef hspi1;
extern I2C_HandleTypeDef hi2c1;
extern DAC_HandleTypeDef hdac;

/* Hardware Addresses & Commands */
#define MCP1_ADDR (0x20 << 1)
#define MCP2_ADDR (0x21 << 1)

#define MAX7219_REG_DIG0   0x01
#define MAX7219_REG_DIG1   0x02
#define MAX7219_REG_DIG2   0x03
#define MAX7219_REG_DECODE 0x09
#define MAX7219_REG_INTENS 0x0A
#define MAX7219_REG_SCAN   0x0B
#define MAX7219_REG_SHUTDN 0x0C

/* Button Bit Masks on MCP #1 Port B */
#define BTN_UP      (1 << 0)
#define BTN_DOWN    (1 << 1)
#define BTN_MODE    (1 << 2)
#define BTN_SW3     (1 << 3)

/* System Modes */
typedef enum {
    MODE_FREQ = 0,
    MODE_SHAPE,
    MODE_OFFSET,
    MODE_SCALE,
    MODE_COUNT
} SystemMode_t;

typedef enum {
    WAVE_SINE = 0,
    WAVE_TRIANGLE,
    WAVE_SQUARE
} Waveform_t;

/* Active & Staged System Configurations */
typedef struct {
    uint16_t freq_raw;      // 0 to 999 (e.g. 125 = 12.5)
    uint8_t  freq_unit;     // 0: Hz ('H'), 1: kHz ('K'), 2: MHz ('M')
    Waveform_t shape;       // SINE, TRIANGLE, SQUARE
    int16_t  offset_decivolt; // -30 to +30 (-3.0V to +3.0V)
    uint8_t  scale_idx;     // 0 to 7 (maps to CD4051 channel)
} GeneratorSettings_t;

static GeneratorSettings_t active_cfg = {
    .freq_raw = 100,
    .freq_unit = 1,
    .shape = WAVE_SINE,
    .offset_decivolt = 0,
    .scale_idx = 0
};

static GeneratorSettings_t staged_cfg;
static bool command_mode_active = false;
static SystemMode_t current_mode = MODE_FREQ;

/* --- Display Helpers --- */

void MAX7219_Send(uint8_t reg, uint8_t val) {
    uint8_t packet[2] = {reg, val};
    HAL_GPIO_WritePin(GPIOA, MAX7219_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, packet, 2, 50);
    HAL_GPIO_WritePin(GPIOA, MAX7219_CS_Pin, GPIO_PIN_SET);
}

void MCP_Write16(uint16_t dev_addr, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    HAL_I2C_Master_Transmit(&hi2c1, dev_addr, buf, 2, 50);
}

void Set17Seg(uint32_t pattern) {
    MCP_Write16(MCP1_ADDR, 0x12, (uint8_t)(pattern & 0xFF));
    MCP_Write16(MCP1_ADDR, 0x13, (uint8_t)((pattern >> 8) & 0xFF));
    MCP_Write16(MCP2_ADDR, 0x12, (uint8_t)((pattern >> 16) & 0x01));
}

/* 17-Segment Basic Character Patterns */
#define CHAR_BLANK 0x00000
#define CHAR_H     0x000F6
#define CHAR_K     0x02470
#define CHAR_M     0x00536
#define CHAR_S     0x0018D
#define CHAR_I     0x01209
#define CHAR_N     0x02136
#define CHAR_T     0x01201
#define CHAR_R     0x020F7
#define CHAR_Q     0x0203F

void ShowModeBanner(char banner) {
    MAX7219_Send(MAX7219_REG_DECODE, 0x00); // Raw segment mode for banner
    if (banner == 'F') {
        MAX7219_Send(MAX7219_REG_DIG2, 0x47); // 'F'
        MAX7219_Send(MAX7219_REG_DIG1, 0x00);
        MAX7219_Send(MAX7219_REG_DIG0, 0x00);
    } else if (banner == 'S') {
        MAX7219_Send(MAX7219_REG_DIG2, 0x5B); // 'S'
        MAX7219_Send(MAX7219_REG_DIG1, 0x00);
        MAX7219_Send(MAX7219_REG_DIG0, 0x00);
    } else if (banner == 'O') {
        MAX7219_Send(MAX7219_REG_DIG2, 0x7E); // 'O'
        MAX7219_Send(MAX7219_REG_DIG1, 0x00);
        MAX7219_Send(MAX7219_REG_DIG0, 0x00);
    } else if (banner == 'X') {
        MAX7219_Send(MAX7219_REG_DIG2, 0x49); // 'X'
        MAX7219_Send(MAX7219_REG_DIG1, 0x00);
        MAX7219_Send(MAX7219_REG_DIG0, 0x00);
    }
    Set17Seg(CHAR_BLANK);
    HAL_Delay(2000);
}

/* Render current state to 7-seg and 17-seg displays */
void UpdateDisplays(void) {
    GeneratorSettings_t *cfg = command_mode_active ? &staged_cfg : &active_cfg;

    switch (current_mode) {
        case MODE_FREQ: {
            MAX7219_Send(MAX7219_REG_DECODE, 0x07); // Decode digits 0, 1, 2
            uint8_t d0 = cfg->freq_raw % 10;
            uint8_t d1 = ((cfg->freq_raw / 10) % 10) | 0x80; // Decimal point on digit 1
            uint8_t d2 = (cfg->freq_raw / 100) % 10;
            MAX7219_Send(MAX7219_REG_DIG0, d0);
            MAX7219_Send(MAX7219_REG_DIG1, d1);
            MAX7219_Send(MAX7219_REG_DIG2, d2);

            if (cfg->freq_unit == 0)      Set17Seg(CHAR_H);
            else if (cfg->freq_unit == 1) Set17Seg(CHAR_K);
            else                          Set17Seg(CHAR_M);
            break;
        }

        case MODE_SHAPE: {
            MAX7219_Send(MAX7219_REG_DECODE, 0x00); // Raw segment mode
            if (cfg->shape == WAVE_SINE) {
                MAX7219_Send(MAX7219_REG_DIG2, 0x5B); // 'S'
                MAX7219_Send(MAX7219_REG_DIG1, 0x30); // 'I'
                MAX7219_Send(MAX7219_REG_DIG0, 0x15); // 'n'
                Set17Seg(CHAR_S);
            } else if (cfg->shape == WAVE_TRIANGLE) {
                MAX7219_Send(MAX7219_REG_DIG2, 0x07); // 't'
                MAX7219_Send(MAX7219_REG_DIG1, 0x05); // 'r'
                MAX7219_Send(MAX7219_REG_DIG0, 0x30); // 'i'
                Set17Seg(CHAR_T);
            } else {
                MAX7219_Send(MAX7219_REG_DIG2, 0x5B); // 'S'
                MAX7219_Send(MAX7219_REG_DIG1, 0x67); // 'q'
                MAX7219_Send(MAX7219_REG_DIG0, 0x05); // 'r'
                Set17Seg(CHAR_Q);
            }
            break;
        }

        case MODE_OFFSET: {
            MAX7219_Send(MAX7219_REG_DECODE, 0x03); // Digits 0, 1 decoded; Digit 2 raw
            int16_t v = cfg->offset_decivolt;
            uint8_t sign_seg = (v < 0) ? 0x01 : 0x00; // 0x01 is segment G (dash)
            if (v < 0) v = -v;

            MAX7219_Send(MAX7219_REG_DIG2, sign_seg);
            MAX7219_Send(MAX7219_REG_DIG1, ((v / 10) % 10) | 0x80); // DP enabled
            MAX7219_Send(MAX7219_REG_DIG0, v % 10);
            Set17Seg(CHAR_BLANK);
            break;
        }

        case MODE_SCALE: {
            MAX7219_Send(MAX7219_REG_DECODE, 0x07);
            // Scaling factors lookup: 0: 0.07, 1: 0.14, 2: 0.28, 3: 0.50, 4: 1.00, 5: 2.00, 6: 4.00, 7: 7.00
            static const uint16_t scale_disp[8] = {7, 14, 28, 50, 100, 200, 400, 700};
            uint16_t val = scale_disp[cfg->scale_idx];
            
            MAX7219_Send(MAX7219_REG_DIG0, val % 10);
            MAX7219_Send(MAX7219_REG_DIG1, (val / 10) % 10);
            MAX7219_Send(MAX7219_REG_DIG2, ((val / 100) % 10) | 0x80); // DP on leading digit
            Set17Seg(CHAR_BLANK);
            break;
        }

        default:
            break;
    }
}

/* --- Hardware Actuation --- */

void ApplyHardwareSettings(void) {
    // 1. Apply DC Offset through DAC1
    float v = active_cfg.offset_decivolt / 10.0f;
    float norm = (v + 3.0f) / 6.0f;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    uint32_t dac_code = (uint32_t)(norm * 4095.0f);
    HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac_code);

    // 2. Select ICL8038 Waveform Output
    if (active_cfg.shape == WAVE_SINE) {
        HAL_GPIO_WritePin(GPIOC, WAVE_SEL0_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, WAVE_SEL1_Pin, GPIO_PIN_RESET);
    } else if (active_cfg.shape == WAVE_TRIANGLE) {
        HAL_GPIO_WritePin(GPIOC, WAVE_SEL0_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOC, WAVE_SEL1_Pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(GPIOC, WAVE_SEL0_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, WAVE_SEL1_Pin, GPIO_PIN_SET);
    }

    // 3. Set CD4051 Scale Mux
    uint8_t s = active_cfg.scale_idx & 0x07;
    HAL_GPIO_WritePin(GPIOC, CD4051_A_Pin, (s & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, CD4051_B_Pin, (s & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, CD4051_C_Pin, (s & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* --- Main Routine & State Machine --- */

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_I2C1_Init();
    MX_DAC_Init();

    HAL_DAC_Start(&hdac, DAC_CHANNEL_1);

    // Initialize MAX7219
    MAX7219_Send(MAX7219_REG_SHUTDN, 0x01);
    MAX7219_Send(MAX7219_REG_SCAN, 0x02);
    MAX7219_Send(MAX7219_REG_INTENS, 0x0A);

    // Initialize MCP #1 & MCP #2
    MCP_Write16(MCP1_ADDR, 0x00, 0x00); // Port A as Output
    MCP_Write16(MCP1_ADDR, 0x01, 0xFF); // Port B as Input (Buttons)
    MCP_Write16(MCP1_ADDR, 0x0D, 0xFF); // Pullups on Port B
    MCP_Write16(MCP2_ADDR, 0x00, 0x00); // Port A as Output

    // Initial hardware output
    ApplyHardwareSettings();
    UpdateDisplays();

    uint8_t last_btn_state = 0xFF;

    while (1) {
        // Poll MCP1 Port B for button status
        uint8_t reg = 0x13;
        uint8_t raw_btns = 0xFF;
        HAL_I2C_Master_Transmit(&hi2c1, MCP1_ADDR, &reg, 1, 20);
        HAL_I2C_Master_Receive(&hi2c1, MCP1_ADDR, &raw_btns, 1, 20);

        uint8_t pressed = (~raw_btns) & last_btn_state; // Trigger on falling edge
        last_btn_state = raw_btns;

        // SW3 toggles Command Mode regardless of current state
        if (pressed & BTN_SW3) {
            command_mode_active = !command_mode_active;
            if (command_mode_active) {
                // Enter Command Mode: copy active settings to staging buffer
                staged_cfg = active_cfg;
                current_mode = MODE_FREQ;
                ShowModeBanner('F');
            } else {
                // Exit Command Mode: discard any uncommitted staging values
                staged_cfg = active_cfg;
            }
            UpdateDisplays();
        }

        // When NOT in Command Mode, all other buttons are strictly ignored
        if (command_mode_active) {
            // Mode Cycle & Value Commit
            if (pressed & BTN_MODE) {
                // Commit staged configuration to active hardware configuration
                active_cfg = staged_cfg;
                ApplyHardwareSettings();

                // Switch to next mode
                current_mode = (SystemMode_t)((current_mode + 1) % MODE_COUNT);
                if (current_mode == MODE_FREQ)        ShowModeBanner('F');
                else if (current_mode == MODE_SHAPE)  ShowModeBanner('S');
                else if (current_mode == MODE_OFFSET) ShowModeBanner('O');
                else if (current_mode == MODE_SCALE)  ShowModeBanner('X');

                UpdateDisplays();
            }

            // Up Button
            if (pressed & BTN_UP) {
                switch (current_mode) {
                    case MODE_FREQ:
                        if (staged_cfg.freq_raw < 999) staged_cfg.freq_raw++;
                        else {
                            staged_cfg.freq_raw = 100;
                            staged_cfg.freq_unit = (staged_cfg.freq_unit + 1) % 3;
                        }
                        break;
                    case MODE_SHAPE:
                        staged_cfg.shape = (Waveform_t)((staged_cfg.shape + 1) % 3);
                        break;
                    case MODE_OFFSET:
                        if (staged_cfg.offset_decivolt < 30) staged_cfg.offset_decivolt++;
                        break;
                    case MODE_SCALE:
                        if (staged_cfg.scale_idx < 7) staged_cfg.scale_idx++;
                        break;
                    default:
                        break;
                }
                UpdateDisplays();
            }

            // Down Button
            if (pressed & BTN_DOWN) {
                switch (current_mode) {
                    case MODE_FREQ:
                        if (staged_cfg.freq_raw > 100) staged_cfg.freq_raw--;
                        else {
                            staged_cfg.freq_raw = 999;
                            staged_cfg.freq_unit = (staged_cfg.freq_unit == 0) ? 2 : staged_cfg.freq_unit - 1;
                        }
                        break;
                    case MODE_SHAPE:
                        staged_cfg.shape = (staged_cfg.shape == 0) ? 2 : (Waveform_t)(staged_cfg.shape - 1);
                        break;
                    case MODE_OFFSET:
                        if (staged_cfg.offset_decivolt > -30) staged_cfg.offset_decivolt--;
                        break;
                    case MODE_SCALE:
                        if (staged_cfg.scale_idx > 0) staged_cfg.scale_idx--;
                        break;
                    default:
                        break;
                }
                UpdateDisplays();
            }
        }

        HAL_Delay(30); // 30ms polling rate / button debounce
    }
}
```