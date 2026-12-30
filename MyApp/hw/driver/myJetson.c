#include "myJetson.h"
#include "myPanTilt.h"
#include "usart.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define SERVO_SOF0            0xAAu
#define SERVO_SOF1            0x55u
#define SERVO_MSG_CMD         0x01u
#define SERVO_MSG_STAT        0x81u
#define FRAME_SIZE            12u

#define RX_RING_SIZE          128u
#define WATCHDOG_TIMEOUT_MS   500u
#define WATCHDOG_REPORT_MS    500u

typedef struct __attribute__((packed)) {
    uint8_t  sof[2];   /* 0xAA, 0x55 */
    uint8_t  msg_id;   /* 0x01: CMD, 0x81: STAT */
    uint8_t  seq;      /* CMD: seq, STAT: ack_seq */
    uint8_t  mode;     /* CMD: mode(0=vel,1=angle,2=pwm), STAT: status */
    uint8_t  flags;    /* CMD: bit0=enable, bit1=estop, bit2=center, bit3=fire, bit4..5=fire_mode | STAT: bit3=sol_on, bit4..7=shot_seq */
    int16_t  pan;      /* LE */
    int16_t  tilt;     /* LE */
    uint16_t crc16;    /* CRC-16/CCITT-FALSE over bytes [2..9], LE */
} ServoFrame_t;

_Static_assert(sizeof(ServoFrame_t) == FRAME_SIZE, "ServoFrame_t must be 12 bytes");

typedef enum {
    RX_WAIT_SOF0 = 0,
    RX_WAIT_SOF1,
    RX_COLLECT
} RxState_t;

static uint8_t rx_byte;
static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head, rx_tail;

static RxState_t rx_state;
static uint8_t frame_buf[FRAME_SIZE];
static uint8_t frame_pos;

static bool has_valid_cmd;
static bool watchdog_triggered;
static uint8_t last_ack_seq;
static uint32_t last_cmd_tick;
static uint32_t last_watchdog_report_tick;
static uint32_t crc_error_count;

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void armRx(void)
{
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

static void sendStat(uint8_t ack_seq, uint8_t status)
{
    int16_t cur_pan = 0;
    int16_t cur_tilt = 0;
    uint8_t flags = 0;
    panTiltGetStatus(&cur_pan, &cur_tilt, &flags);

    ServoFrame_t stat;
    stat.sof[0] = SERVO_SOF0;
    stat.sof[1] = SERVO_SOF1;
    stat.msg_id = SERVO_MSG_STAT;
    stat.seq    = ack_seq;
    stat.mode   = status;
    stat.flags  = flags;
    stat.pan    = cur_pan;
    stat.tilt   = cur_tilt;

    const uint8_t *raw = (const uint8_t *)&stat;
    stat.crc16 = crc16_ccitt(&raw[2], 8u);

    (void)HAL_UART_Transmit(&huart2, (uint8_t *)raw, FRAME_SIZE, 20);
}

static void handleFrame(const uint8_t *raw12)
{
    uint16_t calc_crc = crc16_ccitt(&raw12[2], 8u);
    uint16_t recv_crc = (uint16_t)raw12[10] | ((uint16_t)raw12[11] << 8);
    if (calc_crc != recv_crc) {
        crc_error_count++;
        sendStat(last_ack_seq, SERVO_STAT_CRC_ERR);
        return;
    }

    ServoFrame_t cmd;
    memcpy(&cmd, raw12, FRAME_SIZE);
    if (cmd.msg_id != SERVO_MSG_CMD) {
        return;
    }

    has_valid_cmd = true;
    watchdog_triggered = false;
    last_ack_seq = cmd.seq;
    last_cmd_tick = HAL_GetTick();

    uint8_t status = panTiltApplyRemote(cmd.mode, cmd.flags, cmd.pan, cmd.tilt);
    sendStat(cmd.seq, status);
}

static void feedParser(uint8_t b)
{
    switch (rx_state) {
    case RX_WAIT_SOF0:
        if (b == SERVO_SOF0) {
            frame_buf[0] = b;
            rx_state = RX_WAIT_SOF1;
        }
        break;
    case RX_WAIT_SOF1:
        if (b == SERVO_SOF1) {
            frame_buf[1] = b;
            frame_pos = 2u;
            rx_state = RX_COLLECT;
        } else if (b == SERVO_SOF0) {
            frame_buf[0] = b;
        } else {
            rx_state = RX_WAIT_SOF0;
        }
        break;
    case RX_COLLECT:
        frame_buf[frame_pos++] = b;
        if (frame_pos >= FRAME_SIZE) {
            rx_state = RX_WAIT_SOF0;
            frame_pos = 0u;
            handleFrame(frame_buf);
        }
        break;
    default:
        rx_state = RX_WAIT_SOF0;
        frame_pos = 0u;
        break;
    }
}

void jetsonInit(void)
{
    rx_head = rx_tail = 0;
    rx_state = RX_WAIT_SOF0;
    frame_pos = 0;
    has_valid_cmd = false;
    watchdog_triggered = false;
    last_ack_seq = 0;
    last_cmd_tick = HAL_GetTick();
    last_watchdog_report_tick = last_cmd_tick;
    crc_error_count = 0;
    armRx();
    printf("JETSON:BIN12_CRC16 ready on USART2(PD5/PD6) 115200 8N1 (0..270.0deg + solenoid)\r\n");
}

void jetsonRxError(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    if (huart2.RxState == HAL_UART_STATE_READY) {
        armRx();
    }
}

void jetsonRxComplete(void)
{
    uint16_t next = (uint16_t)((rx_head + 1u) % RX_RING_SIZE);
    if (next != rx_tail) {
        rx_ring[rx_head] = rx_byte;
        __DMB();
        rx_head = next;
    }
    armRx();
}

void jetsonUpdate(void)
{
    if (huart2.RxState == HAL_UART_STATE_READY) {
        armRx();
    }

    while (rx_tail != rx_head) {
        uint8_t b = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) % RX_RING_SIZE);
        feedParser(b);
    }

    if (!has_valid_cmd) return;
    uint32_t now = HAL_GetTick();
    if ((now - last_cmd_tick) >= WATCHDOG_TIMEOUT_MS) {
        if (!watchdog_triggered) {
            watchdog_triggered = true;
            last_watchdog_report_tick = now;
            panTiltOnWatchdogTimeout();
            sendStat(last_ack_seq, SERVO_STAT_TIMEOUT);
        } else if ((now - last_watchdog_report_tick) >= WATCHDOG_REPORT_MS) {
            last_watchdog_report_tick = now;
            sendStat(last_ack_seq, SERVO_STAT_TIMEOUT);
        }
    }
}
