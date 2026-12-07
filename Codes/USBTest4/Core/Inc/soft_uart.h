/**
  ******************************************************************************
  * @file           : soft_uart.h
  * @brief          : UART driver for STM32G0B1.
  *                   TX on PA14 (Hardware USART2_TX), RX on PA13 (EXTI bit-bang).
  ******************************************************************************
  */

#ifndef __SOFT_UART_H
#define __SOFT_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdarg.h>

/* Pin Definitions according to hardware */
#define SOFT_UART_PORT      GPIOA
#define SOFT_UART_TX_PIN    GPIO_PIN_14  /* PA14 -> Laptop RX (via USB-UART) */
#define SOFT_UART_RX_PIN    GPIO_PIN_13  /* PA13 -> Laptop TX (via USB-UART) */

/* Default Baud Rate */
#define SOFT_UART_DEFAULT_BAUD  9600

/* Function Prototypes */
void SoftUART_Init(uint32_t baudrate);
void SoftUART_TransmitByte(uint8_t byte);
void SoftUART_Print(const char *str);
void SoftUART_Printf(const char *format, ...);
bool SoftUART_ReceiveByte(uint8_t *byte);
bool SoftUART_Available(void);
uint8_t SoftUART_Read(void);

#ifdef __cplusplus
}
#endif

#endif /* __SOFT_UART_H */
