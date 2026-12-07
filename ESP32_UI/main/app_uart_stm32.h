/**
 * @file    app_uart_stm32.h
 * @brief   P2 扩展串口 (UART0 GPIO43/44) <-> STM32 USART3 双向通信任务
 */

#ifndef APP_UART_STM32_H
#define APP_UART_STM32_H

#include <stddef.h>
#include <stdint.h>

void app_uart_stm32_init(void);
void app_uart_stm32_send_raw(const uint8_t *data, size_t len);
void app_uart_stm32_send_fmt(const char *fmt, ...);

#endif /* APP_UART_STM32_H */
