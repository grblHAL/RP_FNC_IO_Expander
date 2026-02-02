/*
  pins.c - I/O expander for RP2040 processors

  Copyright (c) 2025 Terje Io
  
  Based on implementation for STM32F103, Copyright (c) 2023 Mitch Bradley

  https://github.com/bdring/PendantsForFluidNC/tree/main/STM32_Expander

  Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file..
*/

#include "pins.h"

#include "hardware/clocks.h"

static struct {
    port_t *ports[2];
    uint32_t frequency;
    float gradient;
} pwm_cfg[8] = {0};

status_code_t pin_configure_pwm (port_t *port, uint32_t frequency, bool invert)
{
    if(!port->cap.pwm)
        return Status_NotCapable;
    else if(frequency == 0)
       return Status_RangeError;

    uint32_t period, prescaler = 1, slice = pwm_gpio_to_slice_num(port->pin.num), clk = clock_get_hz(clk_sys);

    if(pwm_cfg[slice].frequency != 0 && pwm_cfg[slice].ports[0] != port) 
        frequency = pwm_cfg[slice].frequency;
   
    while(prescaler <= 255 && (period = clk / prescaler / frequency) >= 65535)
        prescaler++;

    if(prescaler > 255)
       return Status_RangeError;

    port->pwm_gradient = pwm_cfg[slice].gradient = (float)period / (float)PWM_MAX_VALUE;

    if(pwm_cfg[slice].ports[0] && pwm_cfg[slice].ports[0] != port)
        pwm_cfg[slice].ports[1] = port;
    else
        pwm_cfg[slice].ports[0] = port;

    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&config, prescaler);
    pwm_config_set_wrap(&config, period);
    pwm_set_gpio_level(port->pin.num, 0);
    pwm_init(slice, &config, true);

    return Status_Ok;
}

status_code_t pin_configure (port_t *port, pin_mode_t mode)
{
    if(!(port->cap.value & mode.cap.value) == mode.cap.value)
        return Status_NotCapable;

    gpio_init(port->pin.num);

    if(mode.cap.output) {
        gpio_set_dir_out_masked64(1ULL << port->pin.num);
        if(mode.cap.pwm) {
            gpio_set_function(port->pin.num, GPIO_FUNC_PWM);
            pin_configure_pwm(port, mode.pwm_frequency, mode.cap.inverted);
        }
        gpio_set_outover(port->pin.num, mode.cap.inverted ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
        gpio_put(port->pin.num, 0);
    } else if(mode.cap.input) {
        gpio_set_dir_in_masked64(1ULL << port->pin.num);
        gpio_set_pulls(port->pin.num, mode.cap.pulldown, mode.cap.pullup);
        gpio_set_inover(port->pin.num, mode.cap.inverted ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
        // attachInterrupt(digitalPinToInterrupt(stm_port), pin_interrupt, CHANGE);
    }

    return Status_Ok;
}

void pin_deinit (port_t *port)
{
    gpio_deinit(port->pin.num);

    if(port->mode.pwm) {

        uint32_t slice = pwm_gpio_to_slice_num(port->pin.num);

        if(pwm_cfg[slice].ports[0] == port) {
            pwm_cfg[slice].ports[0] = pwm_cfg[slice].ports[1];
            pwm_cfg[slice].ports[1] = NULL;
        } else if(pwm_cfg[slice].ports[1] == port)
            pwm_cfg[slice].ports[1] = NULL;
        
        if(pwm_cfg[slice].ports[0] = NULL)
            pwm_cfg[slice].frequency = 0;
    }

    port->mode.value = 0;
}
