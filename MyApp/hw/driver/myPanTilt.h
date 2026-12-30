#ifndef MY_PAN_TILT_H
#define MY_PAN_TILT_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* 270도 서보 기준 공통 상수 (0.1도 단위, 0..2700 = 0.0..270.0deg) */
#define SERVO_MIN_US       500u
#define SERVO_MAX_US       2500u
#define SERVO_CENTER_US    1500u
#define SERVO_MIN_DEG10    0
#define SERVO_MAX_DEG10    2700
#define SERVO_CENTER_DEG10 1350

/* Jetson 프로토콜 status / flags / mode 정의 */
#define SERVO_MODE_VEL     0x00u
#define SERVO_MODE_ANGLE   0x01u
#define SERVO_MODE_PWM     0x02u

#define SERVO_FLAG_ENABLE          0x01u
#define SERVO_FLAG_ESTOP           0x02u
#define SERVO_FLAG_CENTER          0x04u
#define SERVO_FLAG_SOLENOID        0x08u
#define SERVO_FLAG_FIRE            SERVO_FLAG_SOLENOID /* CMD: 트리거(1/0) | STAT: 실제 솔레노이드 ON/OFF */
#define SERVO_FLAG_FIRE_MODE_SHIFT 4u
#define SERVO_FLAG_FIRE_MODE_MASK  0x30u /* CMD bit4..5: 0=SINGLE, 1=BURST(3발), 2=AUTO */
#define SERVO_STAT_SHOT_SEQ_SHIFT  4u
#define SERVO_STAT_SHOT_SEQ_MASK   0xF0u /* STAT bit4..7: 실제 솔레노이드 ON 4비트 순환 카운터(0..15) */

#define SERVO_STAT_OK      0x00u
#define SERVO_STAT_CRC_ERR 0x01u
#define SERVO_STAT_CLAMPED 0x02u
#define SERVO_STAT_TIMEOUT 0x03u
#define SERVO_STAT_ESTOP   0x04u

/* PWM을 중앙(135.0도) 펄스로 시작하고 PC 명령 수신을 준비한다. */
void panTiltInit(void);
/* 지연 없이 PC 명령·Jetson 속도 적분·Slew-rate 이동·왕복 테스트를 처리한다. */
void panTiltUpdate(void);
void panTiltOnRxComplete(UART_HandleTypeDef *uart);
void panTiltOnUartError(UART_HandleTypeDef *uart);

/* Jetson 바이너리 CMD(0x01) 적용 후 STAT status 코드를 반환한다. */
uint8_t panTiltApplyRemote(uint8_t mode, uint8_t flags, int16_t pan, int16_t tilt);
/* Jetson 통신 타임아웃(500ms) 시 속도 정지 및 현재 각도 홀드 */
void panTiltOnWatchdogTimeout(void);
/* 현재 각도(0.1도 단위) 및 상태 플래그 조회 (STAT 0x81 송신용) */
void panTiltGetStatus(int16_t *cur_pan_deg10, int16_t *cur_tilt_deg10, uint8_t *flags_out);
#endif
