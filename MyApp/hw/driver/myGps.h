#ifndef MY_GPS_H
#define MY_GPS_H
#include "main.h"
/* USART 초기화 후 한 번 호출해 GPS 수신을 시작한다. */
void gpsInit(UART_HandleTypeDef *uart);
/* 메인 루프에서 반복 호출해 문장 해석과 상태 출력을 처리한다. */
void gpsUpdate(void);
/* 앱의 공통 UART 콜백에서 호출한다. */
void gpsOnRxComplete(UART_HandleTypeDef *uart);
void gpsOnUartError(UART_HandleTypeDef *uart);
#endif
