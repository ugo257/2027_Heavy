#ifndef HEAVY_LINK_UART_H
#define HEAVY_LINK_UART_H

#include "heavy_link.h"
#include "usart.h"

void heavy_link_uart_init(UART_HandleTypeDef *uart, uint8_t receive_type);
void heavy_link_uart_poll(void);
bool heavy_link_uart_receive(HeavyLinkMessage *message);
bool heavy_link_uart_send(const HeavyLinkMessage *message);
void heavy_link_uart_rx_event(UART_HandleTypeDef *uart, uint16_t count);
void heavy_link_uart_error(UART_HandleTypeDef *uart);

#endif
