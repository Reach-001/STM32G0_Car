/**
 * @file    bsp_uart_link.c
 * @brief   USART3 中断驱动非阻塞环形缓冲实现
 */

#include "bsp_uart_link.h"
#include "usart.h"
#include <string.h>

#define RX_MASK (UART_LINK_RX_BUF_SIZE - 1U)
#define TX_MASK (UART_LINK_TX_BUF_SIZE - 1U)

_Static_assert((UART_LINK_RX_BUF_SIZE & RX_MASK) == 0U, "RX buffer size must be power of 2");
_Static_assert((UART_LINK_TX_BUF_SIZE & TX_MASK) == 0U, "TX buffer size must be power of 2");

static uint8_t           s_rx_buf[UART_LINK_RX_BUF_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static volatile uint32_t s_rx_overflow = 0U;

static uint8_t           s_tx_buf[UART_LINK_TX_BUF_SIZE];
static volatile uint16_t s_tx_head = 0U;
static volatile uint16_t s_tx_tail = 0U;
static volatile uint32_t s_tx_dropped = 0U;

void bsp_uart_link_init(void)
{
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_overflow = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_dropped = 0U;

    /* 清除可能残留的错误标志与接收寄存器 */
    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    while ((USART3->ISR & USART_ISR_RXNE_RXFNE) != 0U)
    {
        (void)USART3->RDR;
    }

    /* 开启接收非空中断（TXE 中断在有待发数据时按需开启） */
    SET_BIT(USART3->CR1, USART_CR1_RXNEIE_RXFNEIE);

    HAL_NVIC_SetPriority(USART3_4_LPUART1_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART3_4_LPUART1_IRQn);
}

void bsp_uart_link_irq_handler(void)
{
    uint32_t isr = USART3->ISR;
    uint32_t cr1 = USART3->CR1;

    /* 1. 清除硬件错误标志，防止 ORE 锁死接收中断 */
    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U)
    {
        USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }

    /* 2. 接收中断：读取字节压入 RX 环形缓冲区 */
    if ((isr & USART_ISR_RXNE_RXFNE) != 0U)
    {
        uint8_t byte = (uint8_t)(USART3->RDR & 0xFFU);
        uint16_t next = (uint16_t)((s_rx_head + 1U) & RX_MASK);
        if (next != s_rx_tail)
        {
            s_rx_buf[s_rx_head] = byte;
            s_rx_head = next;
        }
        else
        {
            s_rx_overflow++;
        }
    }

    /* 3. 发送中断：从 TX 环形缓冲区取字节写入 TDR */
    if (((isr & USART_ISR_TXE_TXFNF) != 0U) && ((cr1 & USART_CR1_TXEIE_TXFNFIE) != 0U))
    {
        if (s_tx_tail != s_tx_head)
        {
            USART3->TDR = s_tx_buf[s_tx_tail];
            s_tx_tail = (uint16_t)((s_tx_tail + 1U) & TX_MASK);
        }
        else
        {
            CLEAR_BIT(USART3->CR1, USART_CR1_TXEIE_TXFNFIE);
        }
    }
}

bool bsp_uart_link_read_byte(uint8_t *out_byte)
{
    if (out_byte == NULL || s_rx_tail == s_rx_head)
    {
        return false;
    }

    *out_byte = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) & RX_MASK);
    return true;
}

uint16_t bsp_uart_link_rx_available(void)
{
    return (uint16_t)((s_rx_head - s_rx_tail) & RX_MASK);
}

uint16_t bsp_uart_link_write(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U)
    {
        return 0U;
    }

    uint16_t written = 0U;
    for (uint16_t i = 0U; i < len; i++)
    {
        uint16_t next = (uint16_t)((s_tx_head + 1U) & TX_MASK);
        if (next == s_tx_tail)
        {
            s_tx_dropped += (uint32_t)(len - written);
            break;
        }
        s_tx_buf[s_tx_head] = data[i];
        s_tx_head = next;
        written++;
    }

    if (written > 0U)
    {
        SET_BIT(USART3->CR1, USART_CR1_TXEIE_TXFNFIE);
    }
    return written;
}

uint16_t bsp_uart_link_write_str(const char *str)
{
    if (str == NULL)
    {
        return 0U;
    }
    return bsp_uart_link_write((const uint8_t *)str, (uint16_t)strlen(str));
}

uint32_t bsp_uart_link_get_rx_overflow(void)
{
    return s_rx_overflow;
}

uint32_t bsp_uart_link_get_tx_dropped(void)
{
    return s_tx_dropped;
}
