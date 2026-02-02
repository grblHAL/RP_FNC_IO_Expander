/*
  main.c - I/O expander for RP2040 processors

  Copyright (c) 2025 Terje Io
  
  Based on implementation for STM32F103, Copyright (c) 2023 Mitch Bradley

  https://github.com/bdring/PendantsForFluidNC/tree/main/STM32_Expander

  Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file..
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "hardware/uart.h"

#include "ports.h"
#include "uart.h"

#if BT_ENABLE
    #include "bt.h"
    #include <pico/cyw43_arch.h>
    #include "hardware/structs/systick.h"
#endif

#define BOARD_NAME "Airedale v1.1"
#define FW_VERSION "v1.0"

#define FNC_ACK     0xB2  // Command accepted character
#define FNC_NAK     0xB3  // Command rejected character
#define FNC_RST     0xB4  // Expander restarted character
#define FNC_LOW     0xC4  // Start of two-character sequence; second is port number
#define FNC_HIGH    0xC5  // Start of two-character sequence; second is port number
#define FNC_PINBASE 0x80  // Port number offset in second character

#define PinLowFirst     0x0100
#define PinLowLast      0x013f
#define PinHighFirst    0x0140
#define PinHighLast     0x017f
#define SetPWM          0x10000

#define EXPANDER_BAUD   115200
#define PENDANT_BAUD    115200

uint32_t utf8_cmd = 0;
volatile int32_t pendant_eol = 0, pendant_cmd = 0;
volatile uint32_t elapsed_ticks = 0;
io_stream_t expander, pendant;

static inline void expander_ack (void)
{
    expander.write_char(FNC_ACK);
}

static inline void expander_nak (const char *msg)
{
//    debug_print("[MSG:ERR: ");
//    debug_print(msg);
//    debug_println("]");
    expander.write_char(FNC_NAK);
}

static void expander_ack_nak (bool ok, const char* errmsg) {
    if(ok)
        expander_ack();
    else
        expander_nak(errmsg);
}

void expander_feedback (const char* msg)
{
    char line[128] = "(EXP,";
    strcat(line, msg);
    strcat(line, ")\n");
    expander.write(line);
}

void report_port_state (uint8_t port_num, bool active)
{
    uint8_t out[2];

    out[0] = active ? FNC_LOW : FNC_HIGH;
    out[1] = FNC_PINBASE + port_num;

    expander.write_n(out, 2);
}

pin_mode_t parse_io_mode (char *args)
{
    pin_mode_t mode = {0};
    char *arg = strtok(args, ",");

    while(arg) {

        if(strcasecmp(arg, "low") == 0)
            mode.cap.inverted = 1;
        else if(strcasecmp(arg, "out") == 0)
            mode.cap.output = 1;
        else if(strcasecmp(arg, "in") == 0)
            mode.cap.input = 1;
        else if(strcasecmp(arg, "pwm") == 0)
            mode.cap.output = mode.cap.pwm = 1;
        else if(strcasecmp(arg, "pu") == 0)
            mode.cap.pullup = 1;
        else if(strcasecmp(arg, "pd") == 0)
            mode.cap.pullup = 1;
        else if(strncasecmp(arg, "frequency=", 10) == 0)
            mode.pwm_frequency = atoi(arg + 10);

        arg = strtok(NULL, ",");
    }

    return mode;
}

char *trim (char *s)
{
    while(*s == ' ')
        s++;
    char *s2 = strchr(s, '\0');
    if(s2 > s) while(*--s2 == ' ')
        *s2 = '\0';

    return s;
}

void expander_handle_command (char *cmd)
{
    if(*cmd == '\0')
        return;

    if(strcmp(cmd, "[MSG:RST]") == 0) {
        port_deinit_all();
        return;
    }

    char *s, *args;

    if(!(s = strchr(cmd, ']')))
        return;

    *s = '\0';
    if(!(s = strchr(cmd, ':')) || strncmp(cmd, "[EXP:", 5))
        return;

    if (!strcmp(++s, "ID"))
        expander_feedback("BOARD:" BOARD_NAME ",FW:" FW_VERSION);
    else if((args = strchr(cmd, '='))) {
        *args++ = '\0';
        s = trim(s);
        args = trim(args);
        if(strncmp(s, "io.", 3) != 0) {
            expander_nak("Missing io. specifier");
            return;
        }

        int port = atoi(s + 3);

        bool res = port_configure(port, parse_io_mode(args)) == Status_Ok;
        expander_ack_nak(res, "EXP Error");
        if(res)
            port_report_input(report_port_state, port);
    }

    return;
}

static bool xrecv (uint8_t c);

bool utf8_decode (uint8_t c)
{
    static int32_t count = 0, utf8_c = 0xFFFD;

    if(count == 0 && (c & 0b11000000) == 0b11000000) {
        count = (c & 0b11100000) == 0b11100000 ? (c & 0b00110000) >> 4 : 1;
        if(c & (0b01000000 >> count)) {
            count = 0;
            expander.set_enqueue_rt_handler(xrecv);
        } else
            utf8_c = c & (0b00111111 >> count);
        return true; // utf8_c != 0xFFFD;
    }

    if((c & 0b11000000) != 0b10000000) {
        count = 0;
        utf8_c = 0xFFFD;
    } else {
        utf8_c = (utf8_c << 6) | (c & 0b00111111);
 //       if(count)
        count--;
    }

    if(count == 0) {
        utf8_cmd = utf8_c == 0xFFFD ? 0 : utf8_c;
        utf8_c = 0xFFFD;
        expander.set_enqueue_rt_handler(xrecv);
    }

    return true;
}

static inline bool c_is_eol (int32_t c)
{
    return c == ASCII_CR || c == ASCII_LF; // || c == SERIAL_NO_DATA;
}

static bool xrecv (uint8_t c)
{
    static const char *cmds[] = { "[EXP:", "[MSG:RST]", "[\0" };

    static uint_fast8_t cmdcount = 0;
    static const char *cmd = NULL;
    static bool eol_last = true, passthru = true;

    bool is_eol = c_is_eol(c);

    if((c & 0b11000000) == 0b11000000) {
        expander.set_enqueue_rt_handler(utf8_decode);
        return utf8_decode(c);
    }

    if(c == '[' && eol_last && cmdcount == 0) {
        passthru = false;
        cmdcount++;
    } else if(cmdcount) {
        if(cmdcount == 1) {
            if(c == 'E')
                cmd = cmds[0];
            else if(c == 'M')
                cmd = cmds[1];
            else
                cmd = cmds[2];
       } 
        if(c != cmd[cmdcount]) {
            pendant.write_n(cmd, cmdcount);
            expander.reset_read_buffer();
            cmdcount = 0;
            passthru = true;
        } else if(++cmdcount == (cmd == cmds[0] ? 5 : 9))
            cmdcount = 0;
    }
    
    if(passthru)
        pendant.write_char(c);
    else if(cmdcount == 0 && eol_last && !is_eol)
        passthru = true;

    eol_last = is_eol;

    return passthru;
}

static bool precv (uint8_t c)
{
    static int32_t last_c = 0;

    bool skip = false;

    if(c_is_eol(c)) {
        if(!(skip = c_is_eol(last_c) && last_c != c))
            pendant_eol++;
    } else if((skip = c < ' ' || c >= 0x80 || c == '?' | c == '~' | c == '!'))
        pendant_cmd = c;

    last_c = c;

    return skip;
}

int main()
{
    char cmd[50];
    uint_fast8_t idx = 0;
    int32_t c;
    bool cmd_pending = false;

    port_set_defaults_all();

    memcpy(&expander, serialInit(EXPANDER_BAUD), sizeof(io_stream_t));
#if BT_ENABLE
    uint32_t last_ticks = 0;
    memcpy(&pendant, btInit(PENDANT_BAUD), sizeof(io_stream_t));
    systick_hw->rvr = 999;
    systick_hw->cvr = 0;
  #if RP_MCU == 2040
    systick_hw->csr = M0PLUS_SYST_CSR_TICKINT_BITS | M0PLUS_SYST_CSR_ENABLE_BITS;
  #else
    systick_hw->csr = M33_SYST_CSR_TICKINT_BITS | M33_SYST_CSR_ENABLE_BITS;
  #endif
#else
    memcpy(&pendant, serial1Init(PENDANT_BAUD), sizeof(io_stream_t));
#endif

    expander.set_enqueue_rt_handler(xrecv);
    pendant.set_enqueue_rt_handler(precv);

    expander.write_char(FNC_RST);

    while (true) {

#if BT_ENABLE
        if(last_ticks != elapsed_ticks) {
            last_ticks = elapsed_ticks;
            cyw43_arch_poll();
        }
#endif

        if(pendant_cmd) {
            expander.write_char(pendant_cmd);
            pendant_cmd = 0;
        }

        if(pendant_eol) {

            pendant_eol--; // TODO: -> atomic
            while(!c_is_eol((c = pendant.read())))
                expander.write_char(c);

            expander.write_char(ASCII_LF);
        }

        if(utf8_cmd) {

            uint8_t port_num;
            int32_t value;

            if(utf8_cmd >= SetPWM) {
                value = utf8_cmd - SetPWM;
                port_num = value >> 10;
                value = value & 0x3ff;
            } else if(utf8_cmd >= PinLowFirst && utf8_cmd < PinLowLast) {
                value = 0;
                port_num = utf8_cmd - PinLowFirst;
            } else if(utf8_cmd >= PinHighFirst && utf8_cmd < PinHighLast) {
                value = 1;
                port_num = utf8_cmd - PinHighFirst;
            } else
                value = -1;

            if(value == -1 || port_set_output(port_num, value) != Status_Ok)
                expander_nak("Cannot set output");

            utf8_cmd = 0;
        }

        port_report_inputs(report_port_state);

        if(!cmd_pending)
            cmd_pending = expander.get_rx_buffer_count() > 5;
        else {
            if((c = expander.read()) != SERIAL_NO_DATA) {
                if(c == ASCII_CR || c == ASCII_LF) {
                    cmd[idx] = '\0';
                    cmd_pending = false;
                    idx = 0;
                    expander_handle_command(cmd);
                } else if(idx < sizeof(cmd))
                    cmd[idx++] = c;
            }
        }
    }
}

#if BT_ENABLE
void __not_in_flash_func(isr_systick)(void)
{
    elapsed_ticks++;
}
#endif
