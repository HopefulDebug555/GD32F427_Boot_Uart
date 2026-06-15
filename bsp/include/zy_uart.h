#ifndef ZY_UART_H
#define ZY_UART_H

#include "stdio.h"
#include "stdint.h"

void Uart2Init(void);
void uart_send(uint8_t *data, uint32_t len);
void uart_send_str(const char *str);
void iap_state_machline(void);
void jump_to_app(void);

#endif