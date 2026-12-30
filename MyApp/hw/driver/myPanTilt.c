#include "myPanTilt.h"
#include "mySolenoid.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>

/* 270도 서보 기준(500..2500us = 0.0..270.0deg, 중앙 1500us = 135.0deg).
 * 기구 간섭이 있으면 축별 MIN/MAX(0.1도 단위)만 좁혀서 조정한다. */
#define PAN_MIN_DEG10  SERVO_MIN_DEG10
#define PAN_MAX_DEG10  SERVO_MAX_DEG10
#define TILT_MIN_DEG10 SERVO_MIN_DEG10
#define TILT_MAX_DEG10 SERVO_MAX_DEG10

#define CONTROL_INTERVAL_MS     20u   /* 50Hz PWM 프레임 동기 */
#define SLEW_STEP_DEG10         54    /* 5.4deg/20ms = 270deg/s (0->270도 약 1.0초) */
#define VEL_MAX_DEG10_PER_TICK  27    /* 2.7deg/20ms = 135deg/s (스틱 최대 시) */
#define MANUAL_STEP_DEG10       68    /* PC A/D/W/S 한 번에 약 6.8deg (~50us) */
#define HOLD_MS                 500u
#define COMMAND_BUFFER_SIZE     32u

static int16_t pan_cur_deg10, tilt_cur_deg10;
static int16_t pan_target_deg10, tilt_target_deg10;
static int16_t vel_pan_raw, vel_tilt_raw;
static bool enabled, estop_latched, vel_mode_active;
static bool testing, waiting;
static unsigned test_step;
static uint32_t last_move, hold_started;
static uint8_t rx_byte, commands[COMMAND_BUFFER_SIZE];
static volatile unsigned command_head, command_tail, command_dropped;

/* PC 'T' 왕복 테스트: 팬 왕복 -> 틸트 왕복 -> 중앙(135.0도) 종료 */
static const int16_t test_points_deg10[][2] = {
    {PAN_MIN_DEG10,      SERVO_CENTER_DEG10},
    {PAN_MAX_DEG10,      SERVO_CENTER_DEG10},
    {SERVO_CENTER_DEG10, SERVO_CENTER_DEG10},
    {SERVO_CENTER_DEG10, TILT_MIN_DEG10},
    {SERVO_CENTER_DEG10, TILT_MAX_DEG10},
    {SERVO_CENTER_DEG10, SERVO_CENTER_DEG10}
};

static int16_t clampInt16(int32_t value, int16_t min_val, int16_t max_val, bool *clamped)
{
    if (value < min_val) {
        if (clamped) *clamped = true;
        return min_val;
    }
    if (value > max_val) {
        if (clamped) *clamped = true;
        return max_val;
    }
    return (int16_t)value;
}

static uint16_t angleDeg10ToPwmUs(int16_t angle_0p1)
{
    if (angle_0p1 <= SERVO_MIN_DEG10) return SERVO_MIN_US;
    if (angle_0p1 >= SERVO_MAX_DEG10) return SERVO_MAX_US;
    const uint32_t us_span = (uint32_t)(SERVO_MAX_US - SERVO_MIN_US);
    const uint32_t deg_span = (uint32_t)(SERVO_MAX_DEG10 - SERVO_MIN_DEG10);
    return (uint16_t)(SERVO_MIN_US +
        ((uint32_t)(angle_0p1 - SERVO_MIN_DEG10) * us_span + deg_span / 2u) / deg_span);
}

static int16_t pwmUsToAngleDeg10(uint16_t pulse_us)
{
    if (pulse_us <= SERVO_MIN_US) return SERVO_MIN_DEG10;
    if (pulse_us >= SERVO_MAX_US) return SERVO_MAX_DEG10;
    const uint32_t us_span = (uint32_t)(SERVO_MAX_US - SERVO_MIN_US);
    const uint32_t deg_span = (uint32_t)(SERVO_MAX_DEG10 - SERVO_MIN_DEG10);
    return (int16_t)(SERVO_MIN_DEG10 +
        ((uint32_t)(pulse_us - SERVO_MIN_US) * deg_span + us_span / 2u) / us_span);
}

static void applyPwmOutputs(void)
{
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, angleDeg10ToPwmUs(pan_cur_deg10));
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, angleDeg10ToPwmUs(tilt_cur_deg10));
}

static void reportPosition(void)
{
    uint16_t pan_us = angleDeg10ToPwmUs(pan_cur_deg10);
    uint16_t tilt_us = angleDeg10ToPwmUs(tilt_cur_deg10);
    printf("PT:pan=%uus(%d.%ddeg) tilt=%uus(%d.%ddeg) target=%d.%d/%d.%d pwm=%u estop=%u sol=%u(%s) shot=%u test=%u\r\n",
           (unsigned)pan_us, pan_cur_deg10 / 10, pan_cur_deg10 % 10,
           (unsigned)tilt_us, tilt_cur_deg10 / 10, tilt_cur_deg10 % 10,
           pan_target_deg10 / 10, pan_target_deg10 % 10,
           tilt_target_deg10 / 10, tilt_target_deg10 % 10,
           enabled ? 1u : 0u, estop_latched ? 1u : 0u,
           solenoidIsActive() ? 1u : 0u, solenoidModeName(solenoidGetMode()),
           (unsigned)solenoidGetShotSeq(),
           testing ? 1u : 0u);
    printf(">pan_us:%u\r\n>tilt_us:%u\r\n>pan_deg:%d.%d\r\n>tilt_deg:%d.%d\r\n",
           (unsigned)pan_us, (unsigned)tilt_us,
           pan_cur_deg10 / 10, pan_cur_deg10 % 10,
           tilt_cur_deg10 / 10, tilt_cur_deg10 % 10);
}

static void printHelp(void)
{
    printf("PT:PD12=PAN(%d.%d..%d.%ddeg), PD13=TILT(%d.%d..%d.%ddeg); 50Hz; %u..%uus; center=%uus(%d.%ddeg)\r\n",
           PAN_MIN_DEG10 / 10, PAN_MIN_DEG10 % 10,
           PAN_MAX_DEG10 / 10, PAN_MAX_DEG10 % 10,
           TILT_MIN_DEG10 / 10, TILT_MIN_DEG10 % 10,
           TILT_MAX_DEG10 / 10, TILT_MAX_DEG10 % 10,
           (unsigned)SERVO_MIN_US, (unsigned)SERVO_MAX_US,
           (unsigned)SERVO_CENTER_US,
           SERVO_CENTER_DEG10 / 10, SERVO_CENTER_DEG10 % 10);
    printf("PT:A/D=pan -/+%d.%ddeg, W/S=tilt +/-%d.%ddeg, C=center, F=fire, M=fire mode, T=test, X=stop, 0=PWM off, 1=PWM on, ?=help\r\n",
           MANUAL_STEP_DEG10 / 10, MANUAL_STEP_DEG10 % 10,
           MANUAL_STEP_DEG10 / 10, MANUAL_STEP_DEG10 % 10);
}

static bool startPwm(void)
{
    applyPwmOutputs();
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) == HAL_OK &&
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) == HAL_OK) {
        return true;
    }
    (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_2);
    printf("PT:PWM_START_FAILED\r\n");
    return false;
}

static void stopPwm(void)
{
    (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_2);
    enabled = false;
}

static int16_t stepToward(int16_t current, int16_t target, int16_t max_step)
{
    if (current < target) {
        return (target - current > max_step) ? (int16_t)(current + max_step) : target;
    }
    if (current > target) {
        return (current - target > max_step) ? (int16_t)(current - max_step) : target;
    }
    return current;
}

/* Jetson 12B 바이너리 CMD(0x01) 적용 */
uint8_t panTiltApplyRemote(uint8_t mode, uint8_t flags, int16_t pan, int16_t tilt)
{
    bool clamped = false;
    bool sol_req = (flags & SERVO_FLAG_SOLENOID) != 0u;
    SolenoidFireMode_t fire_mode = (SolenoidFireMode_t)((flags & SERVO_FLAG_FIRE_MODE_MASK) >> SERVO_FLAG_FIRE_MODE_SHIFT);
    testing = false;
    waiting = false;

    /* 1) E-STOP 최우선 처리 및 래칭/해제 (§5.4) */
    if (flags & SERVO_FLAG_ESTOP) {
        estop_latched = true;
        vel_mode_active = false;
        vel_pan_raw = 0;
        vel_tilt_raw = 0;
        pan_target_deg10 = pan_cur_deg10;
        tilt_target_deg10 = tilt_cur_deg10;
        solenoidForceOff(sol_req, true);
        return SERVO_STAT_ESTOP;
    }
    if (estop_latched) {
        /* estop=0 이어도 VEL 모드면 중립(0, 0)일 때만 해제 */
        if (mode == SERVO_MODE_VEL && (pan != 0 || tilt != 0)) {
            solenoidForceOff(sol_req, true);
            return SERVO_STAT_ESTOP;
        }
        estop_latched = false;
    }

    /* 2) ENABLE 제어 */
    if (!(flags & SERVO_FLAG_ENABLE)) {
        vel_mode_active = false;
        vel_pan_raw = 0;
        vel_tilt_raw = 0;
        pan_target_deg10 = pan_cur_deg10;
        tilt_target_deg10 = tilt_cur_deg10;
        if (enabled) stopPwm();
        solenoidForceOff(sol_req, true);
        return SERVO_STAT_OK;
    }
    if (!enabled) {
        enabled = startPwm();
    }

    /* 2.5) 솔레노이드 발사 모드(단발/3점사/연사) 및 트리거 반영 */
    solenoidSetRemote(sol_req, fire_mode);

    /* 3) CENTER 플래그 */
    if (flags & SERVO_FLAG_CENTER) {
        vel_mode_active = false;
        vel_pan_raw = 0;
        vel_tilt_raw = 0;
        pan_target_deg10 = clampInt16(SERVO_CENTER_DEG10, PAN_MIN_DEG10, PAN_MAX_DEG10, &clamped);
        tilt_target_deg10 = clampInt16(SERVO_CENTER_DEG10, TILT_MIN_DEG10, TILT_MAX_DEG10, &clamped);
        return clamped ? SERVO_STAT_CLAMPED : SERVO_STAT_OK;
    }

    /* 4) 제어 모드별 명령 처리 */
    switch (mode) {
    case SERVO_MODE_VEL:
        vel_pan_raw = clampInt16(pan, -1000, 1000, &clamped);
        vel_tilt_raw = clampInt16(tilt, -1000, 1000, &clamped);
        vel_mode_active = true;
        break;
    case SERVO_MODE_ANGLE:
        vel_mode_active = false;
        vel_pan_raw = 0;
        vel_tilt_raw = 0;
        pan_target_deg10 = clampInt16(pan, PAN_MIN_DEG10, PAN_MAX_DEG10, &clamped);
        tilt_target_deg10 = clampInt16(tilt, TILT_MIN_DEG10, TILT_MAX_DEG10, &clamped);
        break;
    case SERVO_MODE_PWM: {
        vel_mode_active = false;
        vel_pan_raw = 0;
        vel_tilt_raw = 0;
        uint16_t pan_us = (uint16_t)clampInt16(pan, (int16_t)SERVO_MIN_US, (int16_t)SERVO_MAX_US, &clamped);
        uint16_t tilt_us = (uint16_t)clampInt16(tilt, (int16_t)SERVO_MIN_US, (int16_t)SERVO_MAX_US, &clamped);
        pan_target_deg10 = clampInt16(pwmUsToAngleDeg10(pan_us), PAN_MIN_DEG10, PAN_MAX_DEG10, &clamped);
        tilt_target_deg10 = clampInt16(pwmUsToAngleDeg10(tilt_us), TILT_MIN_DEG10, TILT_MAX_DEG10, &clamped);
        break;
    }
    default:
        return SERVO_STAT_OK;
    }

    return clamped ? SERVO_STAT_CLAMPED : SERVO_STAT_OK;
}

void panTiltOnWatchdogTimeout(void)
{
    vel_mode_active = false;
    vel_pan_raw = 0;
    vel_tilt_raw = 0;
    pan_target_deg10 = pan_cur_deg10;
    tilt_target_deg10 = tilt_cur_deg10;
    solenoidForceOff(false, false);
}

void panTiltGetStatus(int16_t *cur_pan_deg10, int16_t *cur_tilt_deg10, uint8_t *flags_out)
{
    if (cur_pan_deg10) *cur_pan_deg10 = pan_cur_deg10;
    if (cur_tilt_deg10) *cur_tilt_deg10 = tilt_cur_deg10;
    if (flags_out) {
        uint8_t f = 0u;
        if (enabled) f |= SERVO_FLAG_ENABLE;
        if (estop_latched) f |= SERVO_FLAG_ESTOP;
        if (solenoidIsActive()) f |= SERVO_FLAG_FIRE;
        f |= (uint8_t)((solenoidGetShotSeq() & 0x0Fu) << SERVO_STAT_SHOT_SEQ_SHIFT);
        *flags_out = f;
    }
}

/* PC UART3 1글자 디버그 명령 */
static void processCommand(uint8_t c)
{
    if (c >= 'a' && c <= 'z') c = (uint8_t)(c - 'a' + 'A');
    if (c == '\r' || c == '\n' || c == ' ') return;
    if (c == '?') { printHelp(); reportPosition(); return; }
    if (c == '0') {
        testing = false;
        vel_mode_active = false;
        vel_pan_raw = vel_tilt_raw = 0;
        pan_target_deg10 = pan_cur_deg10;
        tilt_target_deg10 = tilt_cur_deg10;
        solenoidForceOff(false, true);
        stopPwm();
        reportPosition();
        return;
    }
    if (c == '1') {
        estop_latched = false;
        solenoidSetInhibit(false);
        if (!enabled) enabled = startPwm();
        last_move = HAL_GetTick();
        reportPosition();
        return;
    }
    if (c == 'M') {
        (void)solenoidCycleMode();
        reportPosition();
        return;
    }
    if (!enabled) { printf("PT:PWM_OFF Send 1 to enable.\r\n"); return; }
    if (c == 'F') {
        if (estop_latched) {
            printf("SOL:BLOCKED_ESTOP\r\n");
        } else if (!solenoidTriggerOnce()) {
            printf("SOL:BUSY\r\n");
        }
        return;
    }
    vel_mode_active = false;
    vel_pan_raw = vel_tilt_raw = 0;
    switch (c) {
    case 'A': testing = false; pan_target_deg10 = clampInt16((int32_t)pan_target_deg10 - MANUAL_STEP_DEG10, PAN_MIN_DEG10, PAN_MAX_DEG10, NULL); break;
    case 'D': testing = false; pan_target_deg10 = clampInt16((int32_t)pan_target_deg10 + MANUAL_STEP_DEG10, PAN_MIN_DEG10, PAN_MAX_DEG10, NULL); break;
    case 'W': testing = false; tilt_target_deg10 = clampInt16((int32_t)tilt_target_deg10 + MANUAL_STEP_DEG10, TILT_MIN_DEG10, TILT_MAX_DEG10, NULL); break;
    case 'S': testing = false; tilt_target_deg10 = clampInt16((int32_t)tilt_target_deg10 - MANUAL_STEP_DEG10, TILT_MIN_DEG10, TILT_MAX_DEG10, NULL); break;
    case 'C': testing = false; pan_target_deg10 = tilt_target_deg10 = SERVO_CENTER_DEG10; break;
    case 'X':
        testing = false;
        pan_target_deg10 = pan_cur_deg10;
        tilt_target_deg10 = tilt_cur_deg10;
        solenoidForceOff(false, false);
        break;
    case 'T':
        testing = true; waiting = false; test_step = 0;
        pan_target_deg10 = clampInt16(test_points_deg10[0][0], PAN_MIN_DEG10, PAN_MAX_DEG10, NULL);
        tilt_target_deg10 = clampInt16(test_points_deg10[0][1], TILT_MIN_DEG10, TILT_MAX_DEG10, NULL);
        printf("PT:TEST_START\r\n");
        break;
    default: printf("PT:UNKNOWN_COMMAND %c\r\n", c); return;
    }
    reportPosition();
}

void panTiltInit(void)
{
    pan_cur_deg10 = tilt_cur_deg10 = SERVO_CENTER_DEG10;
    pan_target_deg10 = tilt_target_deg10 = SERVO_CENTER_DEG10;
    vel_pan_raw = vel_tilt_raw = 0;
    vel_mode_active = false;
    estop_latched = false;
    testing = waiting = false;
    command_head = command_tail = command_dropped = 0;
    enabled = startPwm();
    last_move = HAL_GetTick();
    printHelp();
    reportPosition();
    if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1) != HAL_OK) {
        printf("PT:RX_START_FAILED\r\n");
    }
}

void panTiltUpdate(void)
{
    if (huart3.RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
    }
    while (command_tail != command_head) {
        uint8_t c = commands[command_tail];
        command_tail = (command_tail + 1u) % COMMAND_BUFFER_SIZE;
        processCommand(c);
    }

    uint32_t now = HAL_GetTick();
    if (!enabled || (now - last_move) < CONTROL_INTERVAL_MS) return;
    last_move = now;

    if (!estop_latched && vel_mode_active) {
        int32_t dp = ((int32_t)vel_pan_raw * VEL_MAX_DEG10_PER_TICK) / 1000;
        int32_t dt = ((int32_t)vel_tilt_raw * VEL_MAX_DEG10_PER_TICK) / 1000;
        pan_target_deg10 = clampInt16((int32_t)pan_target_deg10 + dp, PAN_MIN_DEG10, PAN_MAX_DEG10, NULL);
        tilt_target_deg10 = clampInt16((int32_t)tilt_target_deg10 + dt, TILT_MIN_DEG10, TILT_MAX_DEG10, NULL);
    }

    int16_t prev_pan = pan_cur_deg10;
    int16_t prev_tilt = tilt_cur_deg10;
    pan_cur_deg10 = stepToward(pan_cur_deg10, pan_target_deg10, SLEW_STEP_DEG10);
    tilt_cur_deg10 = stepToward(tilt_cur_deg10, tilt_target_deg10, SLEW_STEP_DEG10);
    applyPwmOutputs();

    if (pan_cur_deg10 == pan_target_deg10 && tilt_cur_deg10 == tilt_target_deg10 &&
        (pan_cur_deg10 != prev_pan || tilt_cur_deg10 != prev_tilt) &&
        !vel_mode_active) {
        reportPosition();
    }

    if (!testing) return;
    if (pan_cur_deg10 != pan_target_deg10 || tilt_cur_deg10 != tilt_target_deg10) {
        waiting = false;
        return;
    }
    if (!waiting) {
        waiting = true;
        hold_started = now;
        return;
    }
    if ((now - hold_started) < HOLD_MS) return;
    waiting = false;
    if (++test_step >= sizeof(test_points_deg10) / sizeof(test_points_deg10[0])) {
        testing = false;
        printf("PT:TEST_DONE\r\n");
        reportPosition();
        return;
    }
    pan_target_deg10 = clampInt16(test_points_deg10[test_step][0], PAN_MIN_DEG10, PAN_MAX_DEG10, NULL);
    tilt_target_deg10 = clampInt16(test_points_deg10[test_step][1], TILT_MIN_DEG10, TILT_MAX_DEG10, NULL);
}

void panTiltOnRxComplete(UART_HandleTypeDef *uart)
{
    if (uart != &huart3) return;
    unsigned next = (command_head + 1u) % COMMAND_BUFFER_SIZE;
    if (next != command_tail) {
        commands[command_head] = rx_byte;
        __DMB();
        command_head = next;
    } else {
        command_dropped++;
    }
    (void)HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
}

void panTiltOnUartError(UART_HandleTypeDef *uart)
{
    if (uart != &huart3) return;
    __HAL_UART_CLEAR_OREFLAG(uart);
    (void)HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
}
