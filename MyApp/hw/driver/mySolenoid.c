#include "mySolenoid.h"
#include "main.h"
#include <stdio.h>

typedef enum {
    SOL_STATE_IDLE = 0,
    SOL_STATE_ON,
    SOL_STATE_OFF_WAIT
} SolState_t;

static SolState_t sol_state;
static SolenoidFireMode_t fire_mode;
static bool gpio_on;
static bool remote_pressed;
static bool local_pressed;
static bool effective_prev;
static bool inhibited;
static bool manual_once_active;
static uint8_t remaining_shots;
static uint16_t auto_shot_count;
static uint8_t shot_seq; /* 실제 솔레노이드 ON 횟수 4비트 순환 카운터 (0..15) */
static uint32_t state_tick;
static uint32_t on_start_tick;

static bool local_raw_prev;
static uint32_t local_changed_tick;

static void writeOutput(bool on, uint32_t now)
{
#if SOLENOID_ACTIVE_HIGH
    GPIO_PinState level = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
#else
    GPIO_PinState level = on ? GPIO_PIN_RESET : GPIO_PIN_SET;
#endif
    if (on) {
        if (!gpio_on) {
            gpio_on = true;
            shot_seq = (uint8_t)((shot_seq + 1u) & 0x0Fu);
            on_start_tick = now;
        }
    } else {
        gpio_on = false;
    }
    HAL_GPIO_WritePin(SOLENOID_GPIO_Port, SOLENOID_Pin, level);
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static SolenoidFireMode_t sanitizeMode(SolenoidFireMode_t mode)
{
    if (mode > SOL_MODE_AUTO) {
        return SOL_MODE_SINGLE;
    }
    return mode;
}

static void startShot(uint32_t now)
{
    sol_state = SOL_STATE_ON;
    state_tick = now;
    writeOutput(true, now);
}

static void stopPulse(uint32_t now)
{
    remaining_shots = 0u;
    auto_shot_count = 0u;
    manual_once_active = false;
    sol_state = SOL_STATE_IDLE;
    state_tick = now;
    writeOutput(false, now);
}

static void handleTrigger(bool pressed, uint32_t now)
{
    bool rising = (!effective_prev && pressed);
    effective_prev = pressed;

    if (!pressed) {
        auto_shot_count = 0u;
        /* 연사(AUTO): 트리거를 떼는 즉시 OFF (디버그 'F' 1회 테스트 제외) */
        if (fire_mode == SOL_MODE_AUTO && !manual_once_active) {
            if (gpio_on || sol_state != SOL_STATE_IDLE) {
                stopPulse(now);
            }
        }
        return;
    }
    if (inhibited) {
        return;
    }
    if (!rising || sol_state != SOL_STATE_IDLE) {
        return;
    }

    manual_once_active = false;
    switch (fire_mode) {
    case SOL_MODE_SINGLE:
        remaining_shots = 0u;
        auto_shot_count = 0u;
        startShot(now);
        break;
    case SOL_MODE_BURST3:
        remaining_shots = (SOLENOID_BURST_SHOTS > 1u)
                              ? (uint8_t)(SOLENOID_BURST_SHOTS - 1u)
                              : 0u;
        auto_shot_count = 0u;
        startShot(now);
        break;
    case SOL_MODE_AUTO:
        remaining_shots = 0u;
        auto_shot_count = 1u;
        startShot(now);
        break;
    default:
        remaining_shots = 0u;
        auto_shot_count = 0u;
        startShot(now);
        break;
    }
}

static void pollLocalButton(uint32_t now)
{
    bool raw = (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET);
    if (raw != local_raw_prev) {
        local_raw_prev = raw;
        local_changed_tick = now;
        return;
    }
    if ((uint32_t)(now - local_changed_tick) >= SOLENOID_LOCAL_BTN_DEBOUNCE_MS) {
        local_pressed = raw;
    }
}

const char *solenoidModeName(SolenoidFireMode_t mode)
{
    switch (mode) {
    case SOL_MODE_SINGLE: return "SINGLE";
    case SOL_MODE_BURST3: return "BURST";
    case SOL_MODE_AUTO:   return "AUTO";
    default:              return "SINGLE";
    }
}

void solenoidInit(void)
{
    uint32_t now = HAL_GetTick();
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    sol_state = SOL_STATE_IDLE;
    fire_mode = SOL_MODE_SINGLE;
    gpio_on = false;
    remote_pressed = false;
    local_raw_prev = (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET);
    local_pressed = local_raw_prev;
    local_changed_tick = now;
    effective_prev = local_pressed;
    inhibited = false;
    manual_once_active = false;
    remaining_shots = 0u;
    auto_shot_count = 0u;
    shot_seq = 0u;
    state_tick = now;
    on_start_tick = now;
    writeOutput(false, now);

    gpio.Pin = SOLENOID_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SOLENOID_GPIO_Port, &gpio);

    printf("SOL:PD14 ready (%s, %ums/%ums, maxOn=%ums, burst=%u, mode=%s)\r\n",
           SOLENOID_ACTIVE_HIGH ? "ACTIVE_HIGH" : "ACTIVE_LOW",
           (unsigned)SOLENOID_ON_MS, (unsigned)SOLENOID_OFF_MS,
           (unsigned)SOLENOID_MAX_CONTINUOUS_ON_MS,
           (unsigned)SOLENOID_BURST_SHOTS,
           solenoidModeName(fire_mode));
}

void solenoidSetMode(SolenoidFireMode_t mode)
{
    SolenoidFireMode_t next = sanitizeMode(mode);
    if (next != fire_mode) {
        fire_mode = next;
        /* 모드 변경 시 진행 중이던 펄스를 안전하게 초기화 */
        stopPulse(HAL_GetTick());
        printf("SOL:MODE=%s\r\n", solenoidModeName(fire_mode));
    }
}

SolenoidFireMode_t solenoidCycleMode(void)
{
    SolenoidFireMode_t next = (SolenoidFireMode_t)(((unsigned)fire_mode + 1u) % 3u);
    solenoidSetMode(next);
    return fire_mode;
}

void solenoidSetInhibit(bool inhibit_output)
{
    inhibited = inhibit_output;
    if (inhibited) {
        stopPulse(HAL_GetTick());
    }
}

void solenoidSetRemote(bool pressed, SolenoidFireMode_t mode)
{
    inhibited = false;
    solenoidSetMode(mode);
    remote_pressed = pressed;
    handleTrigger(remote_pressed || local_pressed, HAL_GetTick());
}

bool solenoidTriggerOnce(void)
{
    if (inhibited || sol_state != SOL_STATE_IDLE) {
        return false;
    }
    uint32_t now = HAL_GetTick();
    remaining_shots = (fire_mode == SOL_MODE_BURST3 && SOLENOID_BURST_SHOTS > 1u)
                          ? (uint8_t)(SOLENOID_BURST_SHOTS - 1u)
                          : 0u;
    auto_shot_count = 0u;
    manual_once_active = (fire_mode == SOL_MODE_AUTO);
    startShot(now);
    return true;
}

void solenoidForceOff(bool remote_pressed_now, bool inhibit_output)
{
    inhibited = inhibit_output;
    remote_pressed = remote_pressed_now;
    effective_prev = (remote_pressed || local_pressed);
    stopPulse(HAL_GetTick());
}

void solenoidUpdate(void)
{
    uint32_t now = HAL_GetTick();
    pollLocalButton(now);

    bool pressed = (remote_pressed || local_pressed);
    handleTrigger(pressed, now);

    /* 하드웨어 코일 과열 보호: 최대 연속 통전 제한 초과 시 강제 차단 */
    if (gpio_on && (uint32_t)(now - on_start_tick) >= SOLENOID_MAX_CONTINUOUS_ON_MS) {
        writeOutput(false, now);
        remaining_shots = 0u;
        auto_shot_count = 0u;
        manual_once_active = false;
        sol_state = SOL_STATE_OFF_WAIT;
        state_tick = now;
        printf("SOL:OVERHEAT_GUARD_OFF\r\n");
        return;
    }

    switch (sol_state) {
    case SOL_STATE_ON:
        if (inhibited) {
            stopPulse(now);
            break;
        }
        if (fire_mode == SOL_MODE_AUTO && !pressed && !manual_once_active) {
            stopPulse(now);
            break;
        }
        if ((uint32_t)(now - state_tick) >= SOLENOID_ON_MS) {
            writeOutput(false, now);
            manual_once_active = false;
            sol_state = SOL_STATE_OFF_WAIT;
            state_tick = now;
        }
        break;
    case SOL_STATE_OFF_WAIT:
        if ((uint32_t)(now - state_tick) >= SOLENOID_OFF_MS) {
            if (!inhibited && remaining_shots > 0u) {
                remaining_shots--;
                startShot(now);
            } else if (!inhibited && fire_mode == SOL_MODE_AUTO && pressed) {
                if (SOLENOID_AUTO_MAX_SHOTS == 0u || auto_shot_count < SOLENOID_AUTO_MAX_SHOTS) {
                    auto_shot_count++;
                    startShot(now);
                } else {
                    sol_state = SOL_STATE_IDLE;
                }
            } else {
                sol_state = SOL_STATE_IDLE;
            }
        }
        break;
    case SOL_STATE_IDLE:
    default:
        break;
    }
}

bool solenoidIsActive(void)
{
    return gpio_on;
}

SolenoidFireMode_t solenoidGetMode(void)
{
    return fire_mode;
}

uint8_t solenoidGetShotSeq(void)
{
    return (uint8_t)(shot_seq & 0x0Fu);
}
