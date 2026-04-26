/**
 * Copyright (c) 2022 Raspberry Pi (Trading) Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "pico/cyw43_arch.h"
#include "pico/unique_id.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "lwip/apps/mqtt.h"
#include "lwip/apps/mqtt_priv.h" // needed to set hostname
#include "lwip/dns.h"
#include <lwip/arch.h>
#include <lwip/err.h>
#include <lwip/ip_addr.h>
#include <pico/time.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/time.h>


#define MQTT_SERVER     "192.168.1.2"
#define WIFI_SSID       "WIFI_SSID"
#define WIFI_PASSWORD   "WIFI_PASS"
//#define MQTT_USERNAME   "USER"
//#define MQTT_PASSWORD   "PASS"

// UART defines
// By default the stdout UART is `uart0`, so we will use the second one
#define UART_ID uart0
#define BAUD_RATE 115200 //115200, 460800, 230400, 921600, max is 4000000

// Pins can be changed, see the GPIO function select table in the datasheet for information on GPIO assignments
#define UART_TX_PIN 0
#define UART_RX_PIN 1

#ifndef MQTT_SERVER
#error Need to define MQTT_SERVER
#endif

#ifndef MQTT_TOPIC_LEN
#define MQTT_TOPIC_LEN 100
#endif

typedef struct {
    mqtt_client_t* mqtt_client_inst;
    struct mqtt_connect_client_info_t mqtt_client_info;
    char data[MQTT_OUTPUT_RINGBUF_SIZE];
    char topic[MQTT_TOPIC_LEN];
    uint32_t len;
    ip_addr_t mqtt_server_address;
    bool connect_done;
    int subscribe_count;
} MQTT_CLIENT_DATA_T;


// keep alive in seconds
#define MQTT_KEEP_ALIVE_S 15

// qos passed to mqtt_subscribe
#define MQTT_SUBSCRIBE_QOS 1

// topic used for last will and testament
#define MQTT_WILL_TOPIC "pico_f19058f6/system/online"
#define MQTT_WILL_MSG   "0"
#define MQTT_WILL_QOS   1

#ifndef MQTT_DEVICE_NAME
#define MQTT_DEVICE_NAME "pico"
#endif

const char *sub_topics[] = {
    "pico_f19058f6/sensor/camera/set",
    "pico_f19058f6/sensor/lidar/0/set",
    "pico_f19058f6/sensor/lidar/1/set",
    "pico_f19058f6/sensor/imu/set",
    "pico_f19058f6/sensor/ground/set",
    "pico_f19058f6/control/v_cmd",
    "pico_f19058f6/control/0/set",
    "pico_f19058f6/control/1/set",
    "pico_f19058f6/led/0/set",
    "pico_f19058f6/led/1/set",
    "pico_f19058f6/buzzer/play_note",
    "pico_f19058f6/buzzer/play_song",
    "pico_f19058f6/buzzer/stop",
    "pico_f19058f6/system/set",
};

const uint sub_topics_len = (sizeof(sub_topics) / sizeof(sub_topics[0]));

static void sub_request_cb(void *arg, err_t err);
static void pub_request_cb(__unused void *arg, err_t err);

static err_t subscribe_to_topic_id(MQTT_CLIENT_DATA_T *client, uint8_t topic_id){
    const char *topic = sub_topics[topic_id];
    if(topic_id >= sub_topics_len){
        return ERR_VAL;
    }
    printf("subscribe to: [%u] - %s\n", topic_id, topic);
    return mqtt_sub_unsub(client->mqtt_client_inst, topic, MQTT_SUBSCRIBE_QOS, sub_request_cb, (void *)client, 1);
}

static void pub_request_cb(__unused void *arg, err_t err) {
    if (err != 0) {
        printf("pub_request_cb failed %d\n", err);
    }
}

static void sub_request_cb(void *arg, err_t err) {
    MQTT_CLIENT_DATA_T* state = (MQTT_CLIENT_DATA_T*)arg;
    if (err != 0) {
        panic("subscribe request failed %d", err);
    }
    subscribe_to_topic_id(state, ++state->subscribe_count);
}

static void mqtt_incoming_data_cb(void *arg, const u8_t *data, u16_t len, u8_t flags) {
    MQTT_CLIENT_DATA_T* state = (MQTT_CLIENT_DATA_T*)arg;
    strncpy(state->data, (const char *)data, len);
    state->len = len;
    state->data[len] = '\0';
    printf("Topic: %s, Message: %s\n", state->topic, state->data);
}

static void mqtt_incoming_publish_cb(void *arg, const char *topic, u32_t tot_len) {
    MQTT_CLIENT_DATA_T* state = (MQTT_CLIENT_DATA_T*)arg;
    strncpy(state->topic, topic, sizeof(state->topic));
}

static void mqtt_connection_cb(mqtt_client_t *client, void *arg, mqtt_connection_status_t status) {
    MQTT_CLIENT_DATA_T* state = (MQTT_CLIENT_DATA_T*)arg;
    if (status == MQTT_CONNECT_ACCEPTED) {
        state->connect_done = true;
        state->subscribe_count = 0;

        // start to subscribe to the topics
        subscribe_to_topic_id(state, state->subscribe_count);

        // indicate online
        if (state->mqtt_client_info.will_topic) {
            mqtt_publish(state->mqtt_client_inst, 
                state->mqtt_client_info.will_topic, 
                "1", 
                1, 
                MQTT_WILL_QOS, 
                true, 
                pub_request_cb, 
                state);
        }
    } else if (status == MQTT_CONNECT_DISCONNECTED) {
        if (!state->connect_done) {
            panic("Failed to connect to mqtt server");
        }
    }
    else {
        panic("Unexpected status");
    }
}

static void start_client(MQTT_CLIENT_DATA_T *state) {
#if LWIP_ALTCP && LWIP_ALTCP_TLS
    const int port = MQTT_TLS_PORT;
    INFO_printf("Using TLS\n");
#else
    const int port = MQTT_PORT;
    printf("Warning: Not using TLS\n");
#endif

    state->mqtt_client_inst = mqtt_client_new();
    if (!state->mqtt_client_inst) {
        panic("MQTT client instance creation error");
    }
    printf("IP address of this device %s\n", ipaddr_ntoa(&(netif_list->ip_addr)));
    printf("Connecting to mqtt server at %s\n", ipaddr_ntoa(&state->mqtt_server_address));

    cyw43_arch_lwip_begin();
    if (mqtt_client_connect(state->mqtt_client_inst, 
                            &state->mqtt_server_address, 
                            port, 
                            mqtt_connection_cb, 
                            state, 
                            &state->mqtt_client_info) != ERR_OK) {
        panic("MQTT broker connection error");
    }
#if LWIP_ALTCP && LWIP_ALTCP_TLS
    // This is important for MBEDTLS_SSL_SERVER_NAME_INDICATION
    mbedtls_ssl_set_hostname(altcp_tls_context(state->mqtt_client_inst->conn), MQTT_SERVER);
#endif
    mqtt_set_inpub_callback(state->mqtt_client_inst, mqtt_incoming_publish_cb, mqtt_incoming_data_cb, state);
    cyw43_arch_lwip_end();
}

// Call back with a DNS result
static void dns_found(const char *hostname, const ip_addr_t *ipaddr, void *arg) {
    MQTT_CLIENT_DATA_T *state = (MQTT_CLIENT_DATA_T*)arg;
    if (ipaddr) {
        state->mqtt_server_address = *ipaddr;
        start_client(state);
    } else {
        panic("dns request failed");
    }
}

int main(void) {
    stdio_init_all();
    
    uart_init(UART_ID, BAUD_RATE);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART); // RX
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART); // TX

    printf("mqtt client starting\n");

    static MQTT_CLIENT_DATA_T state;

    if (cyw43_arch_init()) {
        printf("Failed to inizialize CYW43\n");
        watchdog_reboot(0, 0, 0);
    }

    // Use board unique id
    char unique_id_buf[5];
    pico_get_unique_board_id_string(unique_id_buf, sizeof(unique_id_buf));
    for(int i=0; i < sizeof(unique_id_buf) - 1; i++) {
        unique_id_buf[i] = tolower(unique_id_buf[i]);
    }

    // Generate a unique name, e.g. pico1234
    char client_id_buf[sizeof(MQTT_DEVICE_NAME) + sizeof(unique_id_buf) - 1];
    memcpy(&client_id_buf[0], MQTT_DEVICE_NAME, sizeof(MQTT_DEVICE_NAME) - 1);
    memcpy(&client_id_buf[sizeof(MQTT_DEVICE_NAME) - 1], unique_id_buf, sizeof(unique_id_buf) - 1);
    client_id_buf[sizeof(client_id_buf) - 1] = 0;
    printf("Device name %s\n", client_id_buf);

    state.mqtt_client_info.client_id = client_id_buf;
    state.mqtt_client_info.keep_alive = MQTT_KEEP_ALIVE_S; // Keep alive in sec
#if defined(MQTT_USERNAME) && defined(MQTT_PASSWORD)
    state.mqtt_client_info.client_user = MQTT_USERNAME;
    state.mqtt_client_info.client_pass = MQTT_PASSWORD;
#else
    state.mqtt_client_info.client_user = NULL;
    state.mqtt_client_info.client_pass = NULL;
#endif
    static char will_topic[MQTT_TOPIC_LEN];
    strncpy(will_topic, MQTT_WILL_TOPIC, sizeof(will_topic));
    state.mqtt_client_info.will_topic = will_topic;
    state.mqtt_client_info.will_msg = MQTT_WILL_MSG;
    state.mqtt_client_info.will_qos = MQTT_WILL_QOS;
    state.mqtt_client_info.will_retain = true;

    cyw43_arch_enable_sta_mode();
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK, 30000)) {
        printf("Failed to connect\n");
        watchdog_reboot(0, 0, 0);
    }
    printf("\nConnected to Wifi\n");

    // We are not in a callback so locking is needed when calling lwip
    // Make a DNS request for the MQTT server IP address
    cyw43_arch_lwip_begin();
    int err = dns_gethostbyname(MQTT_SERVER, &state.mqtt_server_address, dns_found, &state);
    cyw43_arch_lwip_end();
    
    if (err == ERR_OK) {
        // We have the address, just start the client
        start_client(&state);
    } else if (err != ERR_INPROGRESS) { // ERR_INPROGRESS means expect a callback
        panic("dns request failed");
    }

    absolute_time_t last_time = 0;

    char payload_buff[512];

    while (!state.connect_done || mqtt_client_is_connected(state.mqtt_client_inst)) {
        cyw43_arch_poll();
        //cyw43_wifi_link_status(&cyw43_state, CYW43_ITF_STA);

        if (absolute_time_diff_us(get_absolute_time(), last_time) <= 0) {
            
            // start publishing if subscribe to all topics
            if (state.subscribe_count == sub_topics_len) {
                // why it keeps growing? Avoid to reach the limit
                if(state.mqtt_client_inst->conn->snd_queuelen < MQTT_REQ_MAX_IN_FLIGHT){
                    absolute_time_t time = get_absolute_time();
                    // simulate a long payload
                    snprintf(payload_buff, sizeof(payload_buff), "{ \"time1\": %llu, \"time2\": %llu, \"time3\": %llu, \"time4\": %llu }", time, time+10, time+100, time+1000);
                    
                    printf("Unacked: %d, ", state.mqtt_client_inst->conn->snd_queuelen);
                    printf("rcv window Size: %u, ", (unsigned int)state.mqtt_client_inst->conn->rcv_wnd);
                    printf("snd window Size: %u, ", (unsigned int)state.mqtt_client_inst->conn->snd_wnd);
                    
                    err = mqtt_publish(state.mqtt_client_inst, 
                                "pico_f19058f6/localization/odom", 
                                payload_buff, 
                                strlen(payload_buff), 
                                0, 
                                0, 
                                pub_request_cb, 
                                &state);
                    
                    if(err != 0){
                        printf("publish error: %i\n", err);
                        last_time = make_timeout_time_ms(5000); // Wait 5 seconds before try to publish again
                    }
                    else {
                        // Force TCP to send the data NOW
                        //tcp_nagle_disable(state.mqtt_client_inst->conn);
                        //tcp_set_flags(state.mqtt_client_inst->conn, TF_ACK_NOW);
                        //tcp_output(state.mqtt_client_inst->conn);

                        printf("publish: %s\n", payload_buff);
                        last_time = make_timeout_time_ms(500);
                    }
                }
            }
        }
        //cyw43_arch_wait_for_work_until(make_timeout_time_ms(10000));
    }

    printf("mqtt client exiting\n");
    return 0;
}
