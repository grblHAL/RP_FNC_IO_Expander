/*
  bt.c - An embedded CNC Controller with rs274/ngc (g-code) support

  Bluetooth comms

  Copyright (c) 2023-2025 Terje Io

  Some parts of the code is based on example code by Espressif, in the public domain

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include "uart.h"

#if BT_ENABLE == 1

#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdio.h>

#include <btstack.h>
#include <pico/cyw43_arch.h>

#include "bt.h"

#define USE_BT_MUTEX 0

#if USE_BT_MUTEX
#define BT_MUTEX_LOCK()   do {} while (xSemaphoreTake(lock, portMAX_DELAY) != pdPASS)
#define BT_MUTEX_UNLOCK() xSemaphoreGive(lock)
static SemaphoreHandle_t lock = NULL;
#else
#define BT_MUTEX_LOCK()
#define BT_MUTEX_UNLOCK()
#endif

typedef struct {
    char device_name[33];
    char service_name[33];
} bluetooth_settings_t;

typedef struct {
    bool connected;
    uint16_t channel;
    uint8_t status;
    char client_mac[18];
} bt_session_t;

const int RFCOMM_SERVER_CHANNEL = 1;

static bool is_up = false, bt_connected = false;
static bluetooth_settings_t bluetooth;
static stream_rx_buffer_t rxbuffer = {0};
static stream_tx_buffer_t txbuffer;
static enqueue_realtime_command_ptr enqueue_realtime_command;
static bt_session_t session;
static uint8_t spp_service_buffer[150];

static enqueue_realtime_command_ptr BTSetRtHandler (enqueue_realtime_command_ptr handler)
{
    enqueue_realtime_command_ptr prev = enqueue_realtime_command;

    if(handler)
        enqueue_realtime_command = handler;

    return prev;
}

static uint32_t btStreamAvailable (void)
{
    uint16_t head = rxbuffer.head, tail = rxbuffer.tail;

    return BUFCOUNT(head, tail, RX_BUFFER_SIZE);
}

static uint16_t btStreamRXFree (void)
{
    uint16_t head = rxbuffer.head, tail = rxbuffer.tail;

    return (RX_BUFFER_SIZE - 1) - BUFCOUNT(head, tail, RX_BUFFER_SIZE);
}

static int32_t btStreamGetC (void)
{
    BT_MUTEX_LOCK();

    uint16_t bptr = rxbuffer.tail;

    if(bptr == rxbuffer.head) {
        BT_MUTEX_UNLOCK();
        return -1; // no data available else EOF
    }

    int32_t data = (int32_t)rxbuffer.data[bptr++];  // Get next character, increment tmp pointer
    rxbuffer.tail = bptr & (RX_BUFFER_SIZE - 1);    // and update pointer

    BT_MUTEX_UNLOCK();

    return data;
}

// Since grbl always sends cr/lf terminated strings we try to send complete strings to improve throughput
static bool btStreamPutC (const uint8_t c)
{
    if(!session.connected)
        return false;

    uint_fast16_t next_head = BUFNEXT(txbuffer.head, txbuffer);

    while(txbuffer.tail == next_head) {         // Buffer full, block until space is available...
//        if(!hal.stream_blocking_callback())
//            return false;
    }

    txbuffer.data[txbuffer.head] = c;           // Add data to buffer
    txbuffer.head = next_head;                  // and update head pointer

    if(c == ASCII_LF && session.connected)
        rfcomm_request_can_send_now_event(session.channel);

    return true;
}

static void btStreamWriteS (const char *data)
{
    uint8_t c, *ptr = (uint8_t *)data;

    if(session.connected) while((c = *ptr++) != '\0')
        btStreamPutC(c);
}

static void btStreamWrite (const uint8_t *s, uint16_t length)
{
    uint8_t *ptr = (uint8_t *)s;

    if(session.connected) while(length--)
        btStreamPutC(*ptr++);
}

static void btStreamFlush (void)
{
    BT_MUTEX_LOCK();

    rxbuffer.tail = rxbuffer.head;

    BT_MUTEX_UNLOCK();
}

static int32_t btTxGetC (void)
{
    if(txbuffer.tail == txbuffer.head)
        return -1; // no data available else EOF

    int32_t data = (int32_t)txbuffer.data[txbuffer.tail];   // Get next character
    txbuffer.tail = BUFNEXT(txbuffer.tail, txbuffer);       // and update pointer

    return data;
}

char *bluetooth_get_device_mac (void)
{
    static char device_mac[18];

    if(is_up) {
        bd_addr_t addr;
        gap_local_bd_addr(addr);
        strcpy(device_mac, bd_addr_to_str(addr));
    } else
        strcpy(device_mac, "-");

    return device_mac;
}

char *bluetooth_get_client_mac (void)
{
    return *session.client_mac ? session.client_mac : NULL;
}
/*
static void report_bt_MAC (bool newopt)
{
    char *client_mac;

    on_report_options(newopt);

    if(newopt)
        hal.stream.write(",BT");
    else {
        hal.stream.write("[BT DEVICE MAC:");
        hal.stream.write(bluetooth_get_device_mac());
        hal.stream.write("]" ASCII_EOL);

        if((client_mac = bluetooth_get_client_mac())) {
            hal.stream.write("[BT CLIENT MAC:");
            hal.stream.write(client_mac);
            hal.stream.write("]" ASCII_EOL);
        }
    }
}
*/
static void lockBluetooth()
{
    async_context_acquire_lock_blocking(cyw43_arch_async_context());
}

static void unlockBluetooth()
{
    async_context_release_lock(cyw43_arch_async_context());
}

static void msg_bt_open_failed (void *data)
{
    /*
    hal.stream.write_all("[MSG:BT RFCOMM channel open failed, status ");
    hal.stream.write_all(uitoa(session.status));
    hal.stream.write_all("]" ASCII_EOL);
    */
}

static bool is_connected (void)
{
    return bt_connected; // return session.connected?
}

static void packetHandler (uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    static uint16_t mtu;
    static uint8_t tx_buf[TX_BUFFER_SIZE];
    static const io_stream_t *stream = NULL;

    UNUSED(channel);

    bd_addr_t event_addr;

    switch (type) {

        case HCI_EVENT_PACKET:
 
            switch (hci_event_packet_get_type(packet)) {

                case HCI_EVENT_PIN_CODE_REQUEST:
                    hci_event_pin_code_request_get_bd_addr(packet, event_addr);
                    gap_pin_code_response(event_addr, "0000");
                    break;

                case RFCOMM_EVENT_INCOMING_CONNECTION:
                    rfcomm_event_incoming_connection_get_bd_addr(packet, event_addr);
                    session.channel = rfcomm_event_incoming_connection_get_rfcomm_cid(packet);
                    rfcomm_accept_connection(session.channel);
                    strcpy(session.client_mac, bd_addr_to_str(event_addr));
                    break;

                case RFCOMM_EVENT_CHANNEL_OPENED:
                    if((session.status = rfcomm_event_channel_opened_get_status(packet)))
                    //    task_add_immediate(msg_bt_open_failed, NULL);
                    session.connected = 0;
                    else {
                        if(!bt_connected) {

                            rxbuffer.tail = rxbuffer.head;  // Flush rx & tx
                            txbuffer.tail = txbuffer.head;  // buffers.

                            bt_connected = 1;

                            mtu = rfcomm_event_channel_opened_get_max_frame_size(packet);
                            session.channel = rfcomm_event_channel_opened_get_rfcomm_cid(packet);
                            session.connected = bt_connected;
                        } // else deny connection...
                    
                        // if(!bt_stream.flags.connected) deny connection...
                    }
                    break;
                
                case RFCOMM_EVENT_CAN_SEND_NOW:
                    {
                        int16_t c;
                        uint16_t len = 0;
                        uint8_t *buf = tx_buf;

                        while(len <= mtu && (c = btTxGetC()) != -1) {
                            *buf++ = (uint8_t)c;
                            len++;
                        }

                        if(len)
                            rfcomm_send(session.channel, tx_buf, len);

                        if(c != -1)
                            rfcomm_request_can_send_now_event(session.channel);
                    }
                    break;

                case RFCOMM_EVENT_CHANNEL_CLOSED:
                    session.channel = 0;
                    session.connected = false;
                    *session.client_mac = '\0';
                    if(stream) {
          //              stream_disconnect(stream);
                        stream = NULL;
                    }
                    bt_connected = false;
                    break;

                default:
                    break;
            }
            break;

        case RFCOMM_DATA_PACKET:;
            char c;
            while(size) {
                c = (char)*packet++;
                if(!enqueue_realtime_command(c)) {

                    uint_fast16_t bptr = (rxbuffer.head + 1) & (RX_BUFFER_SIZE - 1);  // Get next head pointer

                    if(bptr == rxbuffer.tail)               // If buffer full
                        rxbuffer.overflow = 1;              // flag overflow,
                    else {
                        rxbuffer.data[rxbuffer.head] = c;   // else add data to buffer
                        rxbuffer.head = bptr;               // and update pointer
                    }
                }
                size--;
            }
            break;

        default:
            break;
    }
}

static bool bt_start_local (void)
{
    static char device_name[52];
    static btstack_packet_callback_registration_t hci_event_callback;

    if(*bluetooth.device_name == '\0')
        return false;

    strcat(strcpy(device_name, bluetooth.device_name), " 00:00:00:00:00:00");

    cyw43_arch_init();

    hci_event_callback.callback = packetHandler;
    hci_add_event_handler(&hci_event_callback);

    l2cap_init();

#ifdef ENABLE_BLE
    sm_init();
#endif

    rfcomm_init();
    rfcomm_register_service(packetHandler, RFCOMM_SERVER_CHANNEL, 0xffff);

    sdp_init();
    memset(spp_service_buffer, 0, sizeof(spp_service_buffer));
    spp_create_sdp_record(spp_service_buffer, 0x10001, RFCOMM_SERVER_CHANNEL, bluetooth.service_name);
    sdp_register_service(spp_service_buffer);

    gap_discoverable_control(1);
    gap_ssp_set_io_capability(SSP_IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    gap_set_local_name(device_name);

    hci_power_control(HCI_POWER_ON);

    is_up = true;

    return is_up;
}

bool bluetooth_disable (void)
{
    is_up = false;

    return true;
}

const io_stream_t *btInit (uint32_t baud_rate)
{
    static const io_stream_t stream = {
        .read = btStreamGetC,
        .write = btStreamWriteS,
        .write_char = btStreamPutC,
        .write_n = btStreamWrite,
        .get_rx_buffer_free = btStreamRXFree,
        .reset_read_buffer = btStreamFlush,
        .set_enqueue_rt_handler = BTSetRtHandler
    };

    strcpy(bluetooth.device_name, BLUETOOTH_DEVICE);
    strcpy(bluetooth.service_name, BLUETOOTH_SERVICE);

    bt_start_local();

    return &stream;
}

#endif // BT_ENABLE
