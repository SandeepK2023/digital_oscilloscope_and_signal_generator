/**
  ******************************************************************************
  * @file           : signal_gen.h
  * @brief          : Signal Generator Board Peripherals Driver.
  *                   Controls CD4051 MUXes, PA5 DAC DC Offset, and
  *                   Dual MCP23017 IO Expanders (Buttons, LEDs, 17-Seg).
  ******************************************************************************
  */

#ifndef __SIGNAL_GEN_H
#define __SIGNAL_GEN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

/* CD4051 #2 Amplitude Scaling Pinout (HW_connections.txt Section 9) */
#define MUX2_PORT           GPIOB
#define MUX2_PIN            GPIO_PIN_0   /* Pin 15 PB0 -> CD4051 #2 Pin 11 (Bit A/S0) */
#define MUX3_PORT           GPIOA
#define MUX3_PIN            GPIO_PIN_7   /* Pin 14 PA7 -> CD4051 #2 Pin 10 (Bit B/S1) */
#define MUX4_PORT           GPIOA
#define MUX4_PIN            GPIO_PIN_6   /* Pin 13 PA6 -> CD4051 #2 Pin 9  (Bit C/S2) */

/* CD4051 #1 Auxiliary MUX Pinout */
#define MUX0_PORT           GPIOB
#define MUX0_PIN            GPIO_PIN_2   /* Pin 17 PB2 -> CD4051 #1 Pin 11 (Bit A/S0) */
#define MUX1_PORT           GPIOB
#define MUX1_PIN            GPIO_PIN_1   /* Pin 16 PB1 -> CD4051 #1 Pin 10 (Bit B/S1) */

/* I2C Pins for MCP23017 #1 & #2 */
#define I2C_PORT            GPIOB
#define I2C_SCL_PIN         GPIO_PIN_6   /* Pin 30 PB6 */
#define I2C_SDA_PIN         GPIO_PIN_7   /* Pin 31 PB7 */

/* MCP23017 I2C Addresses (7-bit) */
#define MCP1_I2C_ADDR       0x20         /* Buttons, LEDs, DP, Anode Switch */
#define MCP2_I2C_ADDR       0x21         /* 17-Segment Cathodes */

/* MCP23017 Register Addresses */
#define MCP_REG_IODIRA      0x00
#define MCP_REG_IODIRB      0x01
#define MCP_REG_GPPUA       0x0C
#define MCP_REG_GPPUB       0x0D
#define MCP_REG_GPIOA       0x12
#define MCP_REG_GPIOB       0x13
#define MCP_REG_OLATA       0x14
#define MCP_REG_OLATB       0x15

/* Button Masks on MCP #1 Port A (Active LOW) */
#define BTN_SW1_UP          (1U << 0)    /* GPA0 */
#define BTN_SW2_DOWN        (1U << 1)    /* GPA1 */
#define BTN_SW3_ENTER       (1U << 2)    /* GPA2 (Toggle Edit/Run Mode) */
#define BTN_SW4_MODE        (1U << 3)    /* GPA3 (Cycle Param: Freq, Wave, Scale, Offset) */
#define BTN_SW5_RIGHT       (1U << 4)    /* GPA4 */
#define BTN_SW6_LEFT        (1U << 5)    /* GPA5 */

/* Status LED Masks on MCP #1 Port B (Active HIGH) */
#define LED_SIGNAL_ACTIVE   (1U << 0)    /* GPB0: D1 Green */
#define LED_COMMAND_MODE    (1U << 1)    /* GPB1: D2 Yellow */
#define LED_SYSTEM_POWER    (1U << 2)    /* GPB2: D3 Blue (Always ON) */
#define LED_CLIP_WARN       (1U << 3)    /* GPB3: D6 Red */

/* 17-Segment Alphanumeric Glyphs */
#define SEG17_BLANK         0x0000U
#define SEG17_CHAR_S        0x018DU      /* 'S' for Sine */
#define SEG17_CHAR_T        0x1201U      /* 'T' for Triangle */
#define SEG17_CHAR_Q        0x203FU      /* 'Q' for Square */
#define SEG17_CHAR_H        0x00F6U      /* 'H' for Hz */
#define SEG17_CHAR_K        0x2470U      /* 'K' for kHz */
#define SEG17_CHAR_M        0x0536U      /* 'M' for MHz */
#define SEG17_CHAR_V        0x4430U      /* 'V' for Volts */
#define SEG17_CHAR_X        0x5500U      /* 'X' for Scale Factor */

/* Amplitude Scale Factors */
extern const char* const SCALE_FACTOR_NAMES[8];

/* Function Prototypes */
void SignalGen_Hardware_Init(void);
void SignalGen_I2C_Scan(void);
bool SignalGen_VerifyMCP(void);
void SignalGen_PowerOnTest(void);
void SignalGen_SetAmplitudeScale(uint8_t channel_0_to_7);
void SignalGen_SetDCOffsetMillivolts(int16_t mv); /* -3000 mV to +3000 mV */
void SignalGen_SetLEDs(uint8_t led_mask);
uint8_t SignalGen_ReadButtons(void); /* Returns bitmask of pressed buttons (1 = pressed) */
void SignalGen_Set17Segment(uint16_t glyph_mask, bool decimal_point);

#ifdef __cplusplus
}
#endif

#endif /* __SIGNAL_GEN_H */
