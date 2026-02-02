/*
  ports.c - I/O expander for RP2040 processors

  Copyright (c) 2025 Terje Io
  
  Based on implementation for STM32F103, Copyright (c) 2023 Mitch Bradley

  https://github.com/bdring/PendantsForFluidNC/tree/main/STM32_Expander

  Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file..
*/

#include "ports.h"

static uint8_t pin_limit = 0;

static port_t ports[] = {
    { 26, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  0  I0
    {  3, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  1  I1
    {  9, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  2  I2
    {  7, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  3  I3
    { 11, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  4  I4
    { 13, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  5  I5
    { 15, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  6  I6
    { 18, .cap = { .input = 1, .pullup = 1, .pulldown = 1 } },  //  7  I7
    {  2, .cap = { .output = 1, .pwm = 1 } },                   //  8  O0 - PWM slice 1A
    {  6, .cap = { .output = 1, .pwm = 1 } },                   //  9  O1 - PWM slice 3A
    {  8, .cap = { .output = 1, .pwm = 1 } },                   // 10  O2 - PWM slice 4A
    { 10, .cap = { .output = 1, .pwm = 1 } },                   // 11  O3 - PWM slice 5A
    { 12, .cap = { .output = 1, .pwm = 1 } },                   // 12  O4 - PWM slice 6A
    { 14, .cap = { .output = 1, .pwm = 1 } },                   // 13  O5 - PWM slice 7A
    { 16, .cap = { .output = 1, .pwm = 1 } },                   // 14  O6 - PWM slice 0A
    { 20, .cap = { .output = 1, .pwm = 1 } },                   // 15  O7 - PWM slice 2A
    { 17, .cap = { .output = 1, .pwm = 1 } },                   // 16  FET0 - PWM slice 0B
    { 21, .cap = { .output = 1, .pwm = 1 } },                   // 17  FET1 - PWM slice 2B
    { 18, .cap = { .output = 1 } },                             // 18  RGB_LED RED
    { 19, .cap = { .output = 1 } },                             // 19  RGB_LED GREEN
    { 22, .cap = { .output = 1 } },                             // 20  RGB_LED BLUE
};

#define n_ports (sizeof(ports) / sizeof(port_t))

status_code_t port_set_output (uint8_t port_num, int32_t value)
{
    status_code_t err = Status_InvalidPin;

    if(port_num < n_ports) {
        port_t *port = &ports[port_num];
        if(!port->mode.output)
            err = Status_NotInitialized;
        else if(port->mode.pwm) {
            if(value < PWM_MIN_VALUE || value > PWM_MAX_VALUE)
                err = Status_RangeError;
            else
                err = pin_pwm_set_duty(port, value);
        } else
            err = pin_set_state(port, (value != 0) ^ port->mode.inverted);
    }

    return err;
}

bool port_changed (uint8_t port_num)
{
    port_t *port;

    if(port_num < n_ports && (port = &ports[port_num])->mode.input) {

        int new_value = gpio_get(port->pin.num); // ^ pin->mode.inverted;

        if(new_value != port->last_value) {
            if((uint32_t)((get_absolute_time() - port->last_change) / 1000) >= port->debounce_ms) {
                port->last_value = new_value;
                port->last_change = get_absolute_time();
                return true;
            }
        }
    }

    return false;
}

status_code_t port_configure (uint8_t port_num, pin_mode_t mode)
{
    status_code_t err = Status_InvalidPin;

    if(port_num < n_ports) {

        port_t *port = &ports[port_num];

        if((port->cap.value & mode.cap.value) != mode.cap.value)
            err = Status_NotCapable;
        else {
        
            if(mode.cap.input)
                port->last_value = -1;

            if((err = pin_configure(port, mode)) == Status_Ok) {
                port->mode.value = mode.cap.value;
                if(port->mode.input && port_num >= pin_limit)
                    pin_limit = port_num + 1;
            }
        }
    }

    return err;
}

void port_configure_all (void)
{
    for(int i = 0; i < n_ports; i++) {
        port_t *port = &ports[i];
        if(port->cap.input || port->cap.output) {
            pin_configure(port, (pin_mode_t){ .cap.input = port->cap.input, .cap.output = port->cap.output });
        }
    }
}

void port_set_defaults (uint8_t port_num)
{
    if(port_num < n_ports) {
        port_t *port = &ports[port_num];
        port->mode.value = 0;
        port->cap.inverted = 1;
        port->last_value = -1;
        port->debounce_ms = 100;
        port->last_change = 0;
    }
}

void port_set_defaults_all (void)
{
    pin_limit = 0;
    for(size_t port_num = 0; port_num < n_ports; port_num++) {
        port_set_defaults(port_num);
    }

    port_deinit_all();
}

void port_force_update (uint8_t port_num)
{
    if(port_num < n_ports)
        ports[port_num].last_value = -1;
}

void port_force_update_all (void)
{
    for (size_t port = 0; port < pin_limit; port++) {
        port_force_update(port);
    }
}

void port_deinit (uint8_t port_num)
{
    if(port_num < n_ports) {
        port_t *pin = &ports[port_num];
        if (pin->mode.value) {
           // if (pin->mode.pwm)
           //     deinit_pwm(&pin->num);
           // else
                pin_deinit(pin);
            port_set_defaults(port_num);
        }
    }
}

void port_deinit_all (void)
{
    for(size_t port_num = 0; port_num < n_ports; port_num++) {
        port_deinit(port_num);
    }
    
    port_configure(RED_LED, (pin_mode_t){ .cap.output = 1 });
    port_configure(GREEN_LED, (pin_mode_t){ .cap.output = 1 });
    port_configure(BLUE_LED, (pin_mode_t){ .cap.output = 1 });
}

void port_report_input (pin_msg_t send_msg, uint8_t port_num)
{
    port_t *port;
    if((port = &ports[port_num])->mode.input && port_changed(port_num))
        send_msg(port_num, port->last_value == 1);
}

void port_report_inputs (pin_msg_t send_msg)
{
    for (size_t port = 0; port < pin_limit; port++) {
        port_report_input(send_msg, port);
    }
}
