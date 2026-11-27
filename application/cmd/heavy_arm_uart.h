#ifndef HEAVY_ARM_UART_H
#define HEAVY_ARM_UART_H

#include "heavy_arm_cmd.h"
#include "usart.h"

void heavy_arm_uart_init(UART_HandleTypeDef *dr16);
void heavy_arm_uart_poll(void);
bool heavy_arm_uart_dr16(HeavyArmInput *input);

#endif
