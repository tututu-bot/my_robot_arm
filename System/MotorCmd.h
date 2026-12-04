#ifndef ZERO_ARM_MOTOR_CMD_H
#define ZERO_ARM_MOTOR_CMD_H
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"

#define MOTOR_MAX_NUM   6U
#define CMD_LINE_MAX    64U
#define CMD_QUEUE_LEN   8U

typedef struct {
    char  name[20];
    char  args[64];
} MotorCmdItem;

typedef struct {
    const char *name;
    int (*handler)(MotorCmdItem *item);
} MotorCmdTable;

extern QueueHandle_t g_cmdItemQueue;

#ifdef __cplusplus
extern "C" {
    #endif
    void MotorCmdTask(void const *argument);
    #ifdef __cplusplus
}
#endif

#endif