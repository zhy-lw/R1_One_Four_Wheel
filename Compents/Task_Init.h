#ifndef __TASK_INIT_H
#define __TASK_INIT_H

#include "drive_callback.h"
#include "ForceChassis.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Servo.h"

void Task_Init(void);

typedef enum{
    STOP,
    REMOTE,
    AUTO,
}ChassisMode;

#pragma pack(1)
typedef struct
{
    uint8_t head;
    float expectDirection[2];
    float expextVelocity[2];
		ChassisMode Mode;
		uint8_t Action_Sign;
    uint8_t tail;
		uint16_t crc;
} Pack_TransRemote_t;
#pragma pack()

typedef enum{
    Zhangkai,
    Bihe,
}RedMode;

typedef struct {
    // PWM 定时器
    TIM_HandleTypeDef *htim;
    uint32_t Channel;
    // IN1,IN2引脚
    GPIO_TypeDef *DirPort1;
    uint16_t DirPin1;
    GPIO_TypeDef *DirPort2;
    uint16_t DirPin2;
    // 微动开关引脚
    GPIO_TypeDef *LimitPort_Bihe;
    uint16_t LimitPin_Bihe;
    GPIO_TypeDef *LimitPort_Zhangkai;
    uint16_t LimitPin_Zhangkai;
    
    //控制参数
    float value;
    RedMode mode;
} Motor_TypeDef;

#endif
