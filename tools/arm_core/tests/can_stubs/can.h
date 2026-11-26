#ifndef CAN_HAL_STUB_H
#define CAN_HAL_STUB_H
#include <stdint.h>
typedef struct {int instance;} CAN_HandleTypeDef;
typedef struct {uint32_t StdId,ExtId,IDE,RTR,DLC,TransmitGlobalTime;} CAN_TxHeaderTypeDef;
typedef struct {uint32_t StdId,ExtId,IDE,RTR,DLC;} CAN_RxHeaderTypeDef;
typedef struct {uint32_t FilterIdHigh,FilterIdLow,FilterMaskIdHigh,FilterMaskIdLow,FilterFIFOAssignment,FilterBank,FilterMode,FilterScale,FilterActivation,SlaveStartFilterBank;} CAN_FilterTypeDef;
typedef enum {HAL_OK=0,HAL_ERROR=1,HAL_BUSY=2} HAL_StatusTypeDef;
extern CAN_HandleTypeDef hcan1,hcan2;
#define CAN_FILTERMODE_IDLIST 1
#define CAN_FILTERSCALE_16BIT 0
#define CAN_RX_FIFO0 0
#define CAN_RX_FIFO1 1
#define CAN_FILTER_ENABLE 1
#define CAN_IT_RX_FIFO0_MSG_PENDING 1
#define CAN_IT_RX_FIFO1_MSG_PENDING 2
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*,CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*,uint32_t);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*,CAN_TxHeaderTypeDef*,uint8_t*,uint32_t*);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*,uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*,uint32_t,CAN_RxHeaderTypeDef*,uint8_t*);
#endif
