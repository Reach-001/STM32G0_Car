/**
 * @file    bsp_uart_link.h
 * @brief   USART3 (PB10/PB11) 中断驱动收发 + 环形缓冲区（完全非阻塞）
 */

#ifndef BSP_UART_LINK_H
#define BSP_UART_LINK_H

#include "board_config.h"

void     bsp_uart_link_init(void);
void     bsp_uart_link_irq_handler(void);
bool     bsp_uart_link_read_byte(uint8_t *out_byte);
uint16_t bsp_uart_link_rx_available(void);
uint16_t bsp_uart_link_write(const uint8_t *data, uint16_t len);
uint16_t bsp_uart_link_write_str(const char *str);
uint32_t bsp_uart_link_get_rx_overflow(void);
uint32_t bsp_uart_link_get_tx_dropped(void);

#endif /* BSP_UART_LINK_H */
