/**
  ******************************************************************************
  * @file           : ad9833.h
  * @brief          : Header for AD9833 DDS Signal Generator Driver.
  ******************************************************************************
  */

#ifndef __AD9833_H
#define __AD9833_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* AD9833 Pin Definitions according to HW_connections.txt */
#define AD9833_PORT         GPIOB
#define AD9833_SCLK_PIN     GPIO_PIN_3  /* Pin 27 PB3 -> AD9833 Pin 7 (SCLK) */
#define AD9833_SDATA_PIN    GPIO_PIN_5  /* Pin 29 PB5 -> AD9833 Pin 6 (SDATA) */
#define AD9833_FSYNC_PIN    GPIO_PIN_8  /* Pin 32 PB8 -> AD9833 Pin 8 (FSYNC) */

/* Master Clock frequency: 25 MHz oscillator on board */
#define AD9833_MCLK_HZ      25000000UL

/* Waveform Types */
typedef enum {
    AD9833_WAVE_SINE = 0,
    AD9833_WAVE_TRIANGLE = 1,
    AD9833_WAVE_SQUARE = 2
} AD9833_Waveform_t;

/* Function Prototypes */
void AD9833_Init(void);
void AD9833_SetFrequency(uint32_t freq_hz);
void AD9833_SetWaveform(AD9833_Waveform_t wave);
void AD9833_Configure(uint32_t freq_hz, AD9833_Waveform_t wave);
void AD9833_Sleep(void);

#ifdef __cplusplus
}
#endif

#endif /* __AD9833_H */
