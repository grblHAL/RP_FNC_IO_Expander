/*
  expander.h - I/O expander for RP2040 processors

  Copyright (c) 2025 Terje Io
  
  Based on implementation for STM32F103, Copyright (c) 2023 Mitch Bradley

  https://github.com/bdring/PendantsForFluidNC/tree/main/STM32_Expander

  Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file..
*/

#pragma once

typedef union {
    uint8_t value;
    struct {
        uint8_t input    :1,
                output   :1,
                pullup   :1,
                pulldown :1,
                pwm      :1,
                inverted :1,
                unused   :2;
    };
} pin_cap_t;

typedef struct {
    pin_cap_t cap;
    uint16_t pwm_frequency;
 } pin_mode_t;

typedef enum {
    Status_Ok = 0,
    Status_NotInitialized,
    Status_NotCapable,
    Status_RangeError,
    Status_InvalidOption,
    Status_InvalidPin,
} status_code_t;

