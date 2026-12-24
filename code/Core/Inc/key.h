#ifndef __KEY__H
#define __KEY__H

#include "gpio.h"

extern uint8_t key1_status;
extern uint8_t key2_status;
extern uint8_t current_mode;

typedef enum
{
        down,
        up
} KeyStatus;

typedef enum
{
        velocity,
        position
} CurrentMode;

uint8_t get_key_status(uint16_t GPIO_PIN);
#endif
