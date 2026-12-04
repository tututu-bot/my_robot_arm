#ifndef ZERO_ARM_MOTOR_CMD_H
#define ZERO_ARM_MOTOR_CMD_H

#include "StepMotor.h"

#define MOTOR_MAX_NUM   6U

extern StepMotor motors[MOTOR_MAX_NUM];      /* 定义在 CppMain.cpp */

typedef struct {
    char  name[20];          /* 命令名 */
    char  args[64];          /* 参数原文 */
} MotorCmdItem;

typedef struct {
    const char *name;
    int (*handler)(MotorCmdItem *item);
} MotorCmdTable;

void MotorCmdHandler(void);

#endif