#ifndef ZERO_ARM_MOTOR_CMD_H
#define ZERO_ARM_MOTOR_CMD_H
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "usart.h"

#define MOTOR_MAX_NUM   6U
#define CMD_LINE_MAX    64U
#define CMD_QUEUE_LEN   8U
extern QueueHandle_t uartCmdQueue;

typedef struct {
    char  name[20];
    char  args[64];
} MotorCmdItem;

typedef struct {
    const char *name;
    int (*handler)(MotorCmdItem *item);
} MotorCmdTable;

#ifdef __cplusplus
extern "C" {
    #endif
    void MotorCmdTask(void const *argument);
    #ifdef __cplusplus
}
#endif

#endif