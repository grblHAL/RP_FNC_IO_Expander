/*
  pins.h - I/O expander for RP2040 processors

  Copyright (c) 2025 Terje Io
  
  Based on implementation for STM32F103, Copyright (c) 2023 Mitch Bradley

  https://github.com/bdring/PendantsForFluidNC/tree/main/STM32_Expander

  Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file..
*/

#pragma once

#include "pico/time.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

#include "expander.h"

#define PWM_MIN_VALUE 0
#define PWM_MAX_VALUE 1000

typedef struct {
    uint8_t num;
} pin_t;

typedef struct {
    pin_t pin;
    pin_cap_t cap;
    pin_cap_t mode;
    int last_value;
    uint32_t debounce_ms;
    float pwm_gradient;
    absolute_time_t last_change;
} port_t;

void pin_deinit (port_t *port);
status_code_t pin_configure (port_t *port, pin_mode_t mode);
status_code_t pin_configure_pwm (port_t *port, uint32_t frequency, bool invert);

static inline status_code_t pin_pwm_set_duty (port_t *port, uint32_t duty)
{
    pwm_set_gpio_level(port->pin.num, (uint16_t)((float)duty * port->pwm_gradient));

    return Status_Ok;
}

static inline status_code_t pin_set_state (port_t *port, bool high)
{
    gpio_put(port->pin.num, high); //!! inversion!

    return Status_Ok;
}

static inline bool pin_get_state (port_t *port)
{
    return gpio_get(port->pin.num) != 0;
}
