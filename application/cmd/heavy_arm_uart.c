#include "heavy_arm_uart.h"
#include "heavy_link_uart.h"

enum { DR16_TIMEOUT_MS = 80 };

static UART_HandleTypeDef *remote_uart;
static uint8_t remote_bytes[64];
static volatile HeavyArmInput last_rc;
static volatile uint32_t last_rc_ms;
static volatile bool retry, rc_valid;

static void start(void)
{
    if (!remote_uart) return;
    retry = false;
    if (HAL_UARTEx_ReceiveToIdle_DMA(remote_uart, remote_bytes, sizeof(remote_bytes)) == HAL_OK)
        __HAL_DMA_DISABLE_IT(remote_uart->hdmarx, DMA_IT_HT);
    else
        retry = true;
}

void heavy_arm_uart_init(UART_HandleTypeDef *dr16)
{
    remote_uart = dr16;
    start();
}

void heavy_arm_uart_poll(void)
{
    if (retry) start();
}

static void read_dr16(const uint8_t *b)
{
    HeavyArmInput decoded = {0};
    if (!heavy_arm_decode_dr16(b, HEAVY_ARM_DR16_SIZE, &decoded)) return;
    last_rc = decoded;
    last_rc_ms = HAL_GetTick();
    rc_valid = true;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t n)
{
    if (uart != remote_uart) {
        heavy_link_uart_rx_event(uart, n);
        return;
    }
    if (n == HEAVY_ARM_DR16_SIZE) read_dr16(remote_bytes);
    start();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == remote_uart) retry = true;
    else heavy_link_uart_error(uart);
}

bool heavy_arm_uart_dr16(HeavyArmInput *in)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    in->rc_fresh = rc_valid && HAL_GetTick()-last_rc_ms <= DR16_TIMEOUT_MS;
    in->left = last_rc.left;
    in->right = last_rc.right;
    in->left_x = last_rc.left_x;
    in->left_y = last_rc.left_y;
    in->right_x = last_rc.right_x;
    in->right_y = last_rc.right_y;
    in->dial = last_rc.dial;
    __set_PRIMASK(irq);
    return in->rc_fresh;
}

