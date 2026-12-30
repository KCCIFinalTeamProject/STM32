#include "apMain.h"
#include "myJetson.h"
#include "sensorLog.h"
#include "myMpu6050.h"
#include "myGps.h"
#include "myPanTilt.h"
#include "mySolenoid.h"
#include "usart.h"
#include <stdio.h>

#define SAMPLE_INTERVAL_MS 200
#define RETRY_INTERVAL_MS 2000

static bool sensor_ready;
static uint32_t last_sample;
static uint32_t last_imu_plot;
static uint32_t last_retry;
static uint32_t last_report;
static unsigned long samples;

/* printf -> USART3 -> onboard ST-LINK virtual COM port (115200, 8N1). */
int __io_putchar(int ch)
{
    uint8_t byte = (uint8_t)ch;
    (void)HAL_UART_Transmit(&huart3, &byte, 1, 100);
    return ch;
}

/* Fixed-point text avoids the large newlib floating-point formatter stack. */
static void plotValue(const char *name, float value)
{
    int32_t scaled = (int32_t)(value * 1000.0f);
    uint32_t magnitude = scaled < 0 ? (uint32_t)(-scaled) : (uint32_t)scaled;
    printf(">%s:%s%lu.%03lu\r\n", name, scaled < 0 ? "-" : "",
           (unsigned long)(magnitude / 1000),
           (unsigned long)(magnitude % 1000));
}

void apInit(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("\r\nFW:GPS_MPU_PANTILT_SOLENOID_V5\r\n");
    printf("\r\nGPS/MPU test: MPU-6050 on I2C1 PB8/PB9, 400kHz, addr=0x68\r\n");
    printf("Accel: g | Gyro: deg/s\r\n");
    solenoidInit();
    jetsonInit();
    panTiltInit();
    gpsInit(&huart6);
    sensor_ready = mpu6050Init();
    if (!sensor_ready) puts("IMU offline; retrying in background");
    last_sample = last_retry = last_report = HAL_GetTick();
    samples = 0;
}

void apMain(void)
{
    solenoidUpdate();
    jetsonUpdate();
    panTiltUpdate();
    gpsUpdate();
    uint32_t now = HAL_GetTick();
    if (now - last_report >= 1000) {
        last_report = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        if (SENSOR_VERBOSE) printf("MPU:RUN samples=%lu ready=%u\r\n", samples, sensor_ready ? 1 : 0);
    }
    if (!sensor_ready) {
        if (now - last_retry >= RETRY_INTERVAL_MS) {
            if (SENSOR_VERBOSE) printf("[MPU6050] Retrying connection...\r\n");
            sensor_ready = mpu6050Init();
            last_retry = HAL_GetTick();
        }
        return;
    }
    if (now - last_sample >= SAMPLE_INTERVAL_MS) {
        mpu6050Data_t data = {0};
        last_sample = now;
        if (mpu6050Read(&data)) {
            if (now - last_imu_plot >= 1000U) {
                last_imu_plot = now;
                plotValue("accel_x", data.accel_x);
                plotValue("accel_y", data.accel_y);
                plotValue("accel_z", data.accel_z);
                plotValue("gyro_x", data.gyro_x);
                plotValue("gyro_y", data.gyro_y);
                plotValue("gyro_z", data.gyro_z);
            }
            samples++;
        } else {
            printf("[MPU6050] Read failed; check power, SDA/SCL and AD0.\r\n");
            sensor_ready = false;
            last_retry = HAL_GetTick();
        }
    }
}

/* UART6은 GPS, UART3는 PC 팬틸트 명령 수신으로 분배한다. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart2) { jetsonRxComplete(); return; }
    gpsOnRxComplete(uart);
    panTiltOnRxComplete(uart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart2) { jetsonRxError(); return; }
    gpsOnUartError(uart);
    panTiltOnUartError(uart);
}
