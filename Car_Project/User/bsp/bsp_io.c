/**
 * @file    bsp_io.c
 * @brief   板载 LED1/2 与 KEY1~3 非阻塞驱动实现
 */

#include "bsp_io.h"
#include <string.h>

typedef struct
{
    uint8_t         debounce_cnt;
    bool            stable_pressed;
    uint16_t        hold_ticks;
    bool            long_fired;
    bsp_key_event_t pending_evt;
} key_ctx_t;

static const uint16_t s_key_pins[BSP_KEY_COUNT] = { KEY1_Pin, KEY2_Pin, KEY3_Pin };
static key_ctx_t      s_keys[BSP_KEY_COUNT];

void bsp_io_init(void)
{
    memset(s_keys, 0, sizeof(s_keys));
    bsp_led_set(1U, false);
    bsp_led_set(2U, false);
}

void bsp_led_set(uint8_t led_index, bool on)
{
    GPIO_PinState state = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    if (led_index == 1U)
    {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, state);
    }
    else if (led_index == 2U)
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, state);
    }
}

void bsp_led_toggle(uint8_t led_index)
{
    if (led_index == 1U)
    {
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    }
    else if (led_index == 2U)
    {
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    }
}

void bsp_key_scan_10ms(void)
{
    for (uint8_t i = 0U; i < BSP_KEY_COUNT; i++)
    {
        key_ctx_t *k = &s_keys[i];
        bool raw_pressed = (HAL_GPIO_ReadPin(GPIOD, s_key_pins[i]) == KEY_ACTIVE_LEVEL);

        if (raw_pressed != k->stable_pressed)
        {
            k->debounce_cnt++;
            if (k->debounce_cnt >= KEY_DEBOUNCE_TICKS)
            {
                k->debounce_cnt = 0U;
                k->stable_pressed = raw_pressed;
                if (raw_pressed)
                {
                    k->hold_ticks = 0U;
                    k->long_fired = false;
                }
                else if (!k->long_fired)
                {
                    k->pending_evt = BSP_KEY_EVT_SHORT_PRESS;
                }
            }
        }
        else
        {
            k->debounce_cnt = 0U;
            if (k->stable_pressed && !k->long_fired)
            {
                if (k->hold_ticks < KEY_LONG_PRESS_TICKS)
                {
                    k->hold_ticks++;
                }
                if (k->hold_ticks >= KEY_LONG_PRESS_TICKS)
                {
                    k->long_fired = true;
                    k->pending_evt = BSP_KEY_EVT_LONG_PRESS;
                }
            }
        }
    }
}

bsp_key_event_t bsp_key_pop_event(bsp_key_id_t id)
{
    if (id >= BSP_KEY_COUNT)
    {
        return BSP_KEY_EVT_NONE;
    }
    bsp_key_event_t evt = s_keys[id].pending_evt;
    s_keys[id].pending_evt = BSP_KEY_EVT_NONE;
    return evt;
}
