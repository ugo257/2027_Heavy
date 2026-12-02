#include "heavy_link_uart.h"

static UART_HandleTypeDef *link_uart;
static uint8_t rx_bytes[64], tx_bytes[HEAVY_FRAME_SIZE];
static HeavyLinkParserV2 parser;
static volatile HeavyLinkMessage latest;
static volatile uint32_t received_ms;
static uint8_t expected_type;
static volatile bool received;
static volatile bool retry;

static void start_receive(void)
{
    retry = false;
    if (HAL_UARTEx_ReceiveToIdle_DMA(link_uart, rx_bytes, sizeof(rx_bytes)) == HAL_OK)
        __HAL_DMA_DISABLE_IT(link_uart->hdmarx, DMA_IT_HT);
    else
        retry = true;
}

void heavy_link_uart_init(UART_HandleTypeDef *uart, uint8_t receive_type)
{
    link_uart = uart;
    expected_type = receive_type;
    start_receive();
}

void heavy_link_uart_poll(void)
{
    if (retry) start_receive();
}

bool heavy_link_uart_receive(HeavyLinkMessage *message)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool fresh = received && HAL_GetTick() - received_ms <= HEAVY_LINK_TIMEOUT;
    *message = latest;
    __set_PRIMASK(primask);
    return fresh;
}

bool heavy_link_uart_send(const HeavyLinkMessage *message)
{
    if (link_uart->gState != HAL_UART_STATE_READY) return false;
    heavy_link_encode(message, tx_bytes);
    return HAL_UART_Transmit_DMA(link_uart, tx_bytes, sizeof(tx_bytes)) == HAL_OK;
}

void heavy_link_uart_rx_event(UART_HandleTypeDef *uart, uint16_t count)
{
    if (uart != link_uart) return;
    for (unsigned i = 0; i < count && i < sizeof(rx_bytes); ++i) {
        HeavyLinkMessage msg;
        if (heavy_link_byte(&parser, rx_bytes[i], &msg) && msg.type == expected_type) {
            latest = msg;
            received_ms = HAL_GetTick();
            received = true;
        }
    }
    start_receive();
}

void heavy_link_uart_error(UART_HandleTypeDef *uart)
{
    if (uart == link_uart) {
        parser.used = 0;
        retry = true;
    }
}
