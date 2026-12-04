#include "CppMain.h"
#include <cstdio>
#include "main.h"
#include "MotorCmd.h"
#include "StepMotor.h"
#include "cmsis_os.h"

StepMotor motors[MOTOR_MAX_NUM] = {
    StepMotor(1U, 1.0f),
    StepMotor(2U, 51.0f),
    StepMotor(3U, 51.0f),
    StepMotor(4U, 1.0f),
    StepMotor(5U, 1.0f),
    StepMotor(6U, 50.0f),
};

void CppMain(void const *argument){
    (void)argument;

    for (uint8_t i = 0U; i < MOTOR_MAX_NUM; i++){
        motors[i].motorEnable();
    }
    osDelay(200);
    printf("READY\r\n");

    for (;;) { osDelay(1000); }     /* 常驻空转，串口命令由 MotorCmdTask 处理 */
}
