/**
  ******************************************************************************
  * @file           : max7219.h
  * @brief          : Header for MAX7219 7-segment display driver.
  ******************************************************************************
  */

#ifndef __MAX7219_H
#define __MAX7219_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

/* MAX7219 Pin Definitions according to HW_connections.txt */
#define MAX7219_GPIO_PORT       GPIOB
#define MAX7219_CLK_PIN         GPIO_PIN_3  /* PB3 -> 74AHCT125 -> MAX7219 CLK  (Pin 13) */
#define MAX7219_LOAD_PIN        GPIO_PIN_4  /* PB4 -> 74AHCT125 -> MAX7219 LOAD (Pin 12) */
#define MAX7219_DIN_PIN         GPIO_PIN_5  /* PB5 -> 74AHCT125 -> MAX7219 DIN  (Pin 1)  */

/* Number of digits connected on the board (DIG0=LSD, DIG1=Mid, DIG2=MSD) */
#define MAX7219_NUM_DIGITS      3

/*
 * Digit Order:
 * DIG0 (Pin 2)  = Leftmost / MSD (U1)
 * DIG1 (Pin 11) = Middle (U2)
 * DIG2 (Pin 15) = Rightmost / LSD (U3)
 * Setting REVERSE to 0 ensures digit 0 maps directly to DIGIT0.
 */
#define MAX7219_DIGIT_ORDER_REVERSE  0

/* MAX7219 Register Addresses */
#define MAX7219_REG_NOOP        0x00
#define MAX7219_REG_DIGIT0      0x01
#define MAX7219_REG_DIGIT1      0x02
#define MAX7219_REG_DIGIT2      0x03
#define MAX7219_REG_DIGIT3      0x04
#define MAX7219_REG_DIGIT4      0x05
#define MAX7219_REG_DIGIT5      0x06
#define MAX7219_REG_DIGIT6      0x07
#define MAX7219_REG_DIGIT7      0x08
#define MAX7219_REG_DECODE_MODE 0x09
#define MAX7219_REG_INTENSITY   0x0A
#define MAX7219_REG_SCAN_LIMIT  0x0B
#define MAX7219_REG_SHUTDOWN    0x0C
#define MAX7219_REG_DISPLAY_TEST 0x0F

/* Code B special character codes */
#define MAX7219_CHAR_BLANK      0x0F
#define MAX7219_CHAR_DASH       0x0A
#define MAX7219_CHAR_E          0x0B
#define MAX7219_CHAR_H          0x0C
#define MAX7219_CHAR_L          0x0D
#define MAX7219_CHAR_P          0x0E
#define MAX7219_DP_MASK         0x80

/* Function Prototypes */
void MAX7219_Init(void);
void MAX7219_Send(uint8_t reg, uint8_t data);
void MAX7219_SetBrightness(uint8_t intensity); /* 0 (min) to 15 (max) */
void MAX7219_Clear(void);
void MAX7219_SetDigit(uint8_t digit_index, uint8_t value, bool decimal_point);
void MAX7219_DisplayNumber(int number);
void MAX7219_DisplayFloat(float number, uint8_t decimal_places);
void MAX7219_DisplayRawSegments(uint8_t dig0_raw, uint8_t dig1_raw, uint8_t dig2_raw);

#ifdef __cplusplus
}
#endif

#endif /* __MAX7219_H */
