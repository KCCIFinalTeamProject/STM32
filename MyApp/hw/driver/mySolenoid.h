#ifndef MY_SOLENOID_H
#define MY_SOLENOID_H

#include <stdbool.h>
#include <stdint.h>

/* DC 12V 솔레노이드 액추에이터 (TAU-0530T / SZH-TSM003) 구동 설정 (PD14 / Arduino D10)
 * - SOLENOID_ACTIVE_HIGH = 1: MOSFET(IRLZ44N) / 하이레벨 트리거 릴레이 (HIGH = ON, LOW = OFF)
 * - SOLENOID_ACTIVE_HIGH = 0: 로우레벨 트리거 릴레이 모듈 (LOW = ON, HIGH = OFF)
 * - 12V 연사/3점사 동작 시 코일 양단 플라이백 다이오드(1N4007 등) 필수
 */
#define SOLENOID_ACTIVE_HIGH           1u
#define SOLENOID_ON_MS                 100u  /* 1회 통전 시간 (ms, 기구 특성에 맞게 80~100ms 튜닝 가능) */
#define SOLENOID_OFF_MS                100u  /* 발사 간 휴지 시간 (ms) */
#define SOLENOID_BURST_SHOTS           3u    /* 점사 발수 */
#define SOLENOID_MAX_CONTINUOUS_ON_MS  300u  /* 코일 보호용 최대 연속 통전 제한 (ms) */
#define SOLENOID_AUTO_MAX_SHOTS        50u   /* 연사 연속 최대 발수 제한 (약 10초, 코일 과열 보호; 0=무제한) */
#define SOLENOID_LOCAL_BTN_DEBOUNCE_MS 20u   /* 보드 USER_Btn(PC13) 디바운스 (ms) */

typedef enum {
    SOL_MODE_SINGLE = 0,  /* 단발: 상승 엣지 시 1회 */
    SOL_MODE_BURST3 = 1,  /* 3점사: 상승 엣지 시 3회 */
    SOL_MODE_BURST  = 1,  /* v1.2 프로토콜 별칭 (점사 = SOLENOID_BURST_SHOTS) */
    SOL_MODE_AUTO   = 2   /* 연사: 누르는 동안 반복, 떼면 즉시 OFF */
} SolenoidFireMode_t;

void solenoidInit(void);
void solenoidUpdate(void);

/* Jetson 원격 제어 반영: 발사 버튼 상태(pressed) + 발사 모드(mode) */
void solenoidSetRemote(bool pressed, SolenoidFireMode_t mode);
/* E-STOP, ENABLE=0, 통신 타임아웃 시 즉시 차단 */
void solenoidForceOff(bool remote_pressed_now, bool inhibit_output);
/* 수동/디버그용: 발사 모드 설정·순환 및 1회 트리거 */
void solenoidSetMode(SolenoidFireMode_t mode);
SolenoidFireMode_t solenoidCycleMode(void);
void solenoidSetInhibit(bool inhibit_output);
bool solenoidTriggerOnce(void);

/* 상태 조회 (STAT 0x81 flags 반영 및 로그용) */
bool solenoidIsActive(void);
SolenoidFireMode_t solenoidGetMode(void);
uint8_t solenoidGetShotSeq(void);
const char *solenoidModeName(SolenoidFireMode_t mode);

#endif
