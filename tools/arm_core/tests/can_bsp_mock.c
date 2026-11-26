#include "bsp_can.h"
#include <assert.h>
#include <stdio.h>
CAN_HandleTypeDef hcan1={1},hcan2={2};
static uint32_t free_level=3;static HAL_StatusTypeDef add_result=HAL_OK;static int filters;
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*h,CAN_FilterTypeDef*f){
    filters++;assert(f->FilterIdHigh==f->FilterIdLow&&f->FilterMaskIdHigh==f->FilterIdLow&&f->FilterMaskIdLow==f->FilterIdLow);
    assert(f->FilterBank==(h==&hcan1?0u:14u));assert(f->FilterFIFOAssignment==(h==&hcan1?0u:1u));assert(f->FilterIdLow==(h==&hcan1?17u:24u)<<5);
    assert(f->SlaveStartFilterBank==14&&f->FilterActivation==1&&f->FilterMode==CAN_FILTERMODE_IDLIST&&f->FilterScale==CAN_FILTERSCALE_16BIT);return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*h){(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*h,uint32_t v){(void)h;(void)v;return HAL_OK;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*h){(void)h;return free_level;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*h,CAN_TxHeaderTypeDef*t,uint8_t*b,uint32_t*m){(void)h;(void)t;(void)b;*m=1;return add_result;}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*h,uint32_t f){(void)h;(void)f;return 0;}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*h,uint32_t f,CAN_RxHeaderTypeDef*r,uint8_t*b){(void)h;(void)f;(void)r;(void)b;return HAL_OK;}
float DWT_GetTimeline_ms(void){return 0;}
extern uint8_t CANTransmitTry(CANInstance*);
int main(void){
    CAN_Init_Config_s cfg={.can_handle=&hcan1,.tx_id=1,.rx_id=17};CANInstance*a=CANRegister(&cfg);
    cfg.can_handle=&hcan2;cfg.tx_id=8;cfg.rx_id=24;CANInstance*b=CANRegister(&cfg);assert(filters==2);
    assert(CANTransmitTry(a)==1);free_level=0;assert(CANTransmitTry(b)==2);
    free_level=1;add_result=HAL_BUSY;assert(CANTransmitTry(a)==2);add_result=HAL_ERROR;assert(CANTransmitTry(a)==0);
    puts("BSP CAN overlay PASS: all filter slots, CAN1/CAN2, nonblocking mailbox result");return 0;
}
