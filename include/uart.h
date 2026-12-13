// UART PC 통신 : 9600bps 8N1, 패킷 $종류,필드...*체크섬\n
#pragma once
#include <Arduino.h>
#include <avr/pgmspace.h>

void uart_begin();
void uart_update(); // loop 에서 계속 부른다 (명령 받기, 0.5초마다 상태 보내기)

// 패킷 보내기 : 형식 문자열은 Flash 에 둔다 (RAM 절약)
//   예) EVT("EVT,GATE,%d,%lu", 1, 5230UL)  ->  $EVT,GATE,1,5230*XX\n
void uart_send_P(const char* fmt_P, ...);
#define EVT(fmt, ...) uart_send_P(PSTR(fmt), ##__VA_ARGS__)

extern unsigned long uart_last_rx_ms; // PC 에서 마지막으로 패킷을 받은 시각 (통신 두절 판단용)
