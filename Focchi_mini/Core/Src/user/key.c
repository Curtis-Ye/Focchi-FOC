#include "key.h"

uint8_t key1_status;
uint8_t key2_status;

uint8_t current_mode;

uint8_t get_key_status(uint16_t GPIO_PIN)
{
        GPIO_PinState state = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN);

        if (state == GPIO_PIN_SET)
        {
                return up; // 引脚为高电平
        }
        else
        {
                return down; // 引脚为低电平
        }
}
