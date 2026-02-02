/*
  ports.h - I/O expander for RP2040 processors

  Copyright (c) 2025 Terje Io
  
  Based on implementation for STM32F103, Copyright (c) 2023 Mitch Bradley

  https://github.com/bdring/PendantsForFluidNC/tree/main/STM32_Expander

  Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file..
*/

#pragma once

#include "pins.h"

#define RED_LED     18
#define GREEN_LED   19
#define BLUE_LED    20

typedef void (*pin_msg_t)(uint8_t port_num, bool active);

void port_deinit_all (void);
void port_set_defaults_all (void);
status_code_t port_configure (uint8_t port_num, pin_mode_t mode);
void port_report_input (pin_msg_t send_msg, uint8_t port_num);
void port_report_inputs (pin_msg_t send_msg);
status_code_t port_set_output (uint8_t port_num, int32_t value);
