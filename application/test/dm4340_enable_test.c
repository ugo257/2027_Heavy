/* Standalone test: cmake -B build -G Ninja -DDM4340_ENABLE_TEST=ON
 * CAN1, 1 Mbps. Motor settings read with DMTool: ID=0x32, MST=0x42,
 * MIT, P/V/T ranges +/-12.5 rad, +/-10 rad/s, +/-27 Nm.
 * Ozone: dm_test_enable=1 enables; =0 disables. No position hold.
 * This file replaces robot.c only in the test build. Other RTOS tasks
 * retain CubeMX's idle weak implementations.
 */
#include "can.h"
#include "cmsis_os.h"
#include "iwdg.h"
#include "bsp_dwt.h"
#include "robot.h"
#include <string.h>

#define TEST_CAN (&hcan1)
#define TEST_TX_ID 0x32u
#define TEST_RX_ID 0x42u
#define TEST_PMAX 12.5f
#define TEST_VMAX 10.0f
#define TEST_TMAX 27.0f

volatile uint32_t dm_test_enable = 1;
volatile uint32_t dm_test_tx_count, dm_test_tx_fail, dm_test_rx_count;
volatile uint32_t dm_test_state, dm_test_last_rx_ms, dm_test_can_error;
volatile uint32_t dm_test_init_ok;
volatile float dm_test_position_rad, dm_test_velocity_rad_s, dm_test_torque_nm;
volatile uint32_t dm_test_mos_temp, dm_test_coil_temp;
volatile uint8_t dm_test_rx_raw[8];

/* main.c forwards timer interrupts to this application hook. */
void Shoot_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    (void)htim;
}

static uint8_t Send(const uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox;
    header.StdId = TEST_TX_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;
    if (HAL_CAN_GetTxMailboxesFreeLevel(TEST_CAN) == 0 ||
        HAL_CAN_AddTxMessage(TEST_CAN, &header, (uint8_t *)data, &mailbox) != HAL_OK) {
        ++dm_test_tx_fail;
        return 0;
    }
    ++dm_test_tx_count; /* Queued, not proof of a motor response. */
    return 1;
}

static void Receive(void)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    while (HAL_CAN_GetRxFifoFillLevel(TEST_CAN, CAN_RX_FIFO0)) {
        if (HAL_CAN_GetRxMessage(TEST_CAN, CAN_RX_FIFO0, &header, data) != HAL_OK)
            break;
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
            header.StdId != TEST_RX_ID || header.DLC != 8)
            continue;
        for (unsigned i = 0; i < 8; ++i) dm_test_rx_raw[i] = data[i];
        dm_test_state = data[0] >> 4;
        dm_test_position_rad = ((data[1] << 8) | data[2]) * (2.0f * TEST_PMAX / 65535.0f) - TEST_PMAX;
        dm_test_velocity_rad_s = ((data[3] << 4) | (data[4] >> 4)) * (2.0f * TEST_VMAX / 4095.0f) - TEST_VMAX;
        dm_test_torque_nm = (((data[4] & 15) << 8) | data[5]) * (2.0f * TEST_TMAX / 4095.0f) - TEST_TMAX;
        dm_test_mos_temp = data[6];
        dm_test_coil_temp = data[7];
        dm_test_last_rx_ms = HAL_GetTick();
        ++dm_test_rx_count;
    }
}

void RobotInit(void)
{
    DWT_Init(SystemCoreClock / 1000000u);
    __HAL_DBGMCU_FREEZE_IWDG(); /* Permit Ozone breakpoints. */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = TEST_RX_ID << 5;
    filter.FilterMaskIdHigh = 0x7FFu << 5;
    filter.FilterMaskIdLow = 6; /* Standard data frames only. */
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;
    dm_test_init_ok = HAL_CAN_ConfigFilter(TEST_CAN, &filter) == HAL_OK &&
                      HAL_CAN_Start(TEST_CAN) == HAL_OK;
    HAL_IWDG_Refresh(&hiwdg);
}

void motorControlTask(void *argument)
{
    (void)argument;
    /* Quantized zero P/V/T; Kp=Kd=0. No hold or commanded rotation.
     * The odd-sized signed mapping has a sub-LSB residual at zero. */
    static const uint8_t zero_mit[8] = {0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 0x07, 0xFF};
    uint8_t mode[8];
    uint32_t previous_enable = 2;
    uint32_t last_mode_ms = 0;
    memset(mode, 0xFF, sizeof(mode));
    for (;;) {
        HAL_IWDG_Refresh(&hiwdg);
        Receive();
        uint32_t enabled = dm_test_enable != 0;
        uint32_t now = HAL_GetTick();
        if (enabled != previous_enable ||
            (now - last_mode_ms >= 100 && (!enabled || dm_test_state != 1 || now - dm_test_last_rx_ms > 100))) {
            /* Discard pending commands when the operator changes enable. */
            if (enabled != previous_enable)
                HAL_CAN_AbortTxRequest(TEST_CAN, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
            if (enabled) Send(zero_mit);
            mode[7] = enabled ? 0xFC : 0xFD;
            if (Send(mode)) {
                previous_enable = enabled;
                last_mode_ms = now;
            }
        } else if (enabled) {
            Send(zero_mit);
        }
        dm_test_can_error = HAL_CAN_GetError(TEST_CAN);
        osDelay(10);
    }
}
