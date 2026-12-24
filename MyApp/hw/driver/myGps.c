#include "sensorLog.h"
#include "myGps.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GPS_RX_SIZE 1024
#define GPS_LINE_SIZE 128
#define GPS_RAW_LOG 0 /* 1: NMEA 원문 출력, 0: 상태와 측정값만 출력 */

static UART_HandleTypeDef *gps_uart;
static uint8_t rx_byte, rx_buffer[GPS_RX_SIZE];
/* head는 수신 인터럽트가, tail은 메인 루프가 갱신한다. */
static volatile unsigned rx_head, rx_tail;
static volatile uint32_t rx_count, rx_dropped, uart_errors;
static char line[GPS_LINE_SIZE];
static unsigned line_length, valid_sentences, bad_checksums;
static uint32_t last_report, last_fix;
static bool have_fix;

/* 체크섬의 16진수 문자 하나를 숫자로 바꾼다. 잘못된 문자는 -1 반환. */
static int hexDigit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* NMEA 도·분 좌표를 십진수 도 × 10^7로 변환한다.
 * digits는 위도 2, 경도 3이며 남위(S)·서경(W)는 음수로 저장한다. */
static bool coordinate(const char *v, const char *hem, unsigned digits, int32_t *out)
{
    size_t length = strlen(v);
    unsigned whole = digits + 2, degrees = 0, minutes = 0;
    if (length < whole || hem[0] == '\0' || hem[1] != '\0') return false;
    for (unsigned i = 0; i < whole; i++) {
        if (v[i] < '0' || v[i] > '9') return false;
        if (i < digits) degrees = degrees * 10 + (unsigned)(v[i] - '0');
        else minutes = minutes * 10 + (unsigned)(v[i] - '0');
    }
    uint32_t fraction = 0, scale = 1000000;
    if (length > whole) {
        if (v[whole] != '.') return false;
        for (unsigned i = whole + 1; i < length; i++) {
            if (v[i] < '0' || v[i] > '9') return false;
            if (scale) { fraction += (unsigned)(v[i] - '0') * scale; scale /= 10; }
        }
    }
    unsigned limit = digits == 2 ? 90 : 180;
    if (minutes >= 60 || degrees > limit ||
        (degrees == limit && (minutes || fraction))) return false;
    char h = hem[0];
    if (digits == 2 ? (h != 'N' && h != 'S') : (h != 'E' && h != 'W')) return false;
    int32_t result = (int32_t)((int64_t)degrees * 10000000 +
                             ((int64_t)minutes * 10000000 + fraction + 30) / 60);
    *out = (h == 'S' || h == 'W') ? -result : result;
    return true;
}

/* 정수 좌표를 소수점 7자리 Teleplot 형식(>이름:값)으로 출력한다. */
static void printCoordinate(const char *name, int32_t value)
{
    uint32_t magnitude = value < 0 ? (uint32_t)(-value) : (uint32_t)value;
    printf(">%s:%s%lu.%07lu\r\n", name, value < 0 ? "-" : "",
           (unsigned long)(magnitude / 10000000),
           (unsigned long)(magnitude % 10000000));
}

/* 완성된 NMEA 문장의 체크섬을 검사하고, GGA에서 위치·위성 수를 읽는다.
 * 위치가 유효할 때만 위도·경도를 출력한다. */
static void parseLine(void)
{
#if GPS_RAW_LOG
    printf("GPS:NMEA %s\r\n", line);
#endif
    char *star = strchr(line, '*');
    if (!star || strlen(star + 1) != 2) { bad_checksums++; return; }
    int high = hexDigit(star[1]), low = hexDigit(star[2]);
    /* $와 * 사이 문자를 XOR한 값이 수신 체크섬과 같아야 한다. */
    uint8_t sum = 0;
    for (char *c = line + 1; c < star; c++) sum ^= (uint8_t)*c;
    if (high < 0 || low < 0 || sum != (uint8_t)((high << 4) | low)) {
        bad_checksums++;
        return;
    }
    valid_sentences++;
    *star = '\0';
    /* 위치 미확정 시 빈 필드도 있으므로, 빈 항목을 건너뛰는 strtok은 쓰지 않는다. */
    char *fields[20] = {line};
    unsigned count = 1;
    for (char *c = line; *c && count < 20; c++)
        if (*c == ',') { *c = '\0'; fields[count++] = c + 1; }
    if (strlen(fields[0]) != 6 || strcmp(fields[0] + 3, "GGA") || count < 10) return;
    /* GGA 항목: 1=UTC, 2~5=위도·경도·방향, 6=위치 품질, 7=사용 위성 수. */
    unsigned quality = (unsigned)strtoul(fields[6], NULL, 10);
    unsigned satellites = (unsigned)strtoul(fields[7], NULL, 10);
    int32_t lat, lon;
    have_fix = quality > 0 && coordinate(fields[2], fields[3], 2, &lat) &&
               coordinate(fields[4], fields[5], 3, &lon);
    if (SENSOR_VERBOSE) printf("GPS:%s UTC=%s quality=%u satellites=%u\r\n",
           have_fix ? "FIX" : "NO_FIX", fields[1], quality, satellites);
    printf(">gps_fix:%u\r\n>gps_satellites:%u\r\n", have_fix ? 1 : 0, satellites);
    if (have_fix) {
        last_fix = HAL_GetTick();
        printCoordinate("latitude", lat);
        printCoordinate("longitude", lon);
    }
}

/* 앱 초기화 시 한 번 호출한다. 버퍼·통계를 초기화하고 1바이트 수신을 시작한다. */
void gpsInit(UART_HandleTypeDef *uart)
{
    gps_uart = uart;
    rx_head = rx_tail = 0;
    rx_count = rx_dropped = uart_errors = 0;
    line_length = valid_sentences = bad_checksums = 0;
    have_fix = false;
    last_report = last_fix = HAL_GetTick();
    printf("GPS:START USART6 PG9(RX) / PG14(TX), 9600 8N1\r\n");
    if (HAL_UART_Receive_IT(gps_uart, &rx_byte, 1) != HAL_OK)
        printf("GPS:RX_START_FAILED\r\n");
}

/* 메인 루프에서 반복 호출한다. 수신 바이트를 문장으로 조립해 해석하고,
 * 3초간 위치 갱신이 없으면 무효화하며 5초마다 수신 통계를 출력한다. */
void gpsUpdate(void)
{
    if (!gps_uart) return;
    /* 오류 등으로 수신 대기가 풀렸다면 다시 시작한다. */
    if (gps_uart->RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(gps_uart, &rx_byte, 1);
    /* $에서 새 문장을 시작하고 줄바꿈에서 해석한다. 손상된 문장은 다음 $까지 버린다. */
    while (rx_tail != rx_head) {
        uint8_t byte = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) % GPS_RX_SIZE;
        if (byte == '$') { line_length = 0; line[line_length++] = '$'; }
        else if (byte == '\r') continue;
        else if (byte == '\n') {
            if (line_length) { line[line_length] = '\0'; parseLine(); }
            line_length = 0;
        } else if (line_length) {
            if (byte >= 32 && byte <= 126 && line_length < sizeof(line) - 1)
                line[line_length++] = (char)byte;
            else line_length = 0;
        }
    }
    uint32_t now = HAL_GetTick();
    if (have_fix && now - last_fix >= 3000) {
        have_fix = false;
        printf("GPS:FIX_STALE\r\n>gps_fix:0\r\n");
    }
    if (SENSOR_VERBOSE && now - last_report >= 5000) {
        last_report = now;
        printf("GPS:RX=%lu valid=%u checksum_error=%u uart_error=%lu dropped=%lu\r\n",
               (unsigned long)rx_count, valid_sentences, bad_checksums,
               (unsigned long)uart_errors, (unsigned long)rx_dropped);
        if (!rx_count) printf("GPS:NO_DATA Check GPS TX -> PG9, common GND, power and baud.\r\n");
    }
}

/* 1바이트 수신 완료 콜백. 링 버퍼에 저장하고 다음 수신을 예약한다.
 * 인터럽트를 짧게 유지하려고 분석·출력은 gpsUpdate()에서 처리한다. */
void gpsOnRxComplete(UART_HandleTypeDef *uart)
{
    if (uart != gps_uart) return;
    rx_count++;
    unsigned next = (rx_head + 1) % GPS_RX_SIZE;
    if (next != rx_tail) {
        rx_buffer[rx_head] = rx_byte;
        __DMB(); /* 바이트 저장을 마친 뒤 head를 공개한다. */
        rx_head = next;
    } else rx_dropped++;
    (void)HAL_UART_Receive_IT(gps_uart, &rx_byte, 1);
}

/* UART 오류 횟수를 기록하고 오류 플래그를 정리한 뒤 수신을 재시도한다. */
void gpsOnUartError(UART_HandleTypeDef *uart)
{
    if (uart != gps_uart) return;
    uart_errors++;
    __HAL_UART_CLEAR_OREFLAG(uart);
    (void)HAL_UART_Receive_IT(uart, &rx_byte, 1);
}
