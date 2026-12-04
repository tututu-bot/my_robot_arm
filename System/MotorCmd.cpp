#include "MotorCmd.h"
#include "StepMotor.h"
#include "usart.h"
#include "cmsis_os.h"
#include <cstdio>
#include <cstring>

extern StepMotor motors[MOTOR_MAX_NUM];
QueueHandle_t g_cmdItemQueue = NULL;

static int cmd_read(MotorCmdItem *item);
static int cmd_movePosAngle(MotorCmdItem *item);
static int cmd_movePosAngles(MotorCmdItem *item);

static const MotorCmdTable motor_cmd_table[] = {
    //read <addr>
    {"read",cmd_read},
    //movePosAngle <addr> <angle>
    {"movePosAngle",cmd_movePosAngle},
    //movePosAngles <a1> <a2> <a3> <a4> <a5> <a6>
    {"movePosAngles",cmd_movePosAngles},
    {NULL,NULL},
};

/* ---------- 按地址找电机 ---------- */
static StepMotor *findMotor(int addr){
    for (uint8_t i = 0U; i < MOTOR_MAX_NUM; i++){
        if ((int)motors[i].getAddr() == addr) { return &motors[i]; }
    }
    return nullptr;
}

/* ---------- read <addr> ---------- */
static int cmd_read(MotorCmdItem *item){
    int addr = 0;
    if (sscanf(item->args, "%d", &addr) != 1){
        printf("ERR: read <addr>\r\n");
        return -1;
    }
    StepMotor *m = findMotor(addr);
    if (m == nullptr){
        printf("ERR: no motor addr=%d\r\n", addr);
        return -1;
    }
    printf("addr=%d angle=%.2f\r\n", addr, m->readAngle());
    return 0;
}

/* ---------- movePosAngle <addr> <deg> ---------- */
static int cmd_movePosAngle(MotorCmdItem *item){
    int   addr = 0;
    float deg  = 0.0f;

    if (sscanf(item->args, "%d %f", &addr, &deg) != 2){
        printf("ERR: movePosAngle <addr> <deg>\r\n");
        return -1;
    }
    StepMotor *m = findMotor(addr);
    if (m == nullptr){
        printf("ERR: no motor addr=%d\r\n", addr);
        return -1;
    }
    m->movePosAngle(deg);
    printf("OK movePosAngle addr=%d deg=%.2f\r\n", addr, deg);
    return 0;
}

/* ---------- movePosAngles <a1> <a2> <a3> <a4> <a5> <a6> ---------- */
static int cmd_movePosAngles(MotorCmdItem *item){
    float a[MOTOR_MAX_NUM] = {0};
    int n = sscanf(item->args, "%f %f %f %f %f %f",
                   &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]);
    if (n != (int)MOTOR_MAX_NUM){
        printf("ERR: need 6 angles, got %d\r\n", n);
        return -1;
    }

    for (uint8_t i = 0U; i < MOTOR_MAX_NUM; i++){
        motors[i].movePosAngle(a[i]);
    }
    printf("OK movePosAngles\r\n");
    return 0;
}

void MotorCmdTask(void const *argument){
    (void)argument;

    MotorCmdItem item;
    for (;;){
        //先赋值 -> 如果无指令，线程阻塞
        if (xQueueReceive(g_cmdItemQueue, &item, portMAX_DELAY) != pdPASS) { continue; }
        //解析消息 -> 查表 -> 执行指令
        bool found = false;
        for (int i = 0; motor_cmd_table[i].name != NULL; i++){
            if (strcmp(item.name, motor_cmd_table[i].name) == 0){
                (void)motor_cmd_table[i].handler(&item);
                found = true;
                break;
            }
        }
        if (!found) { printf("ERR: unknown \"%s\"\r\n", item.name); }
    }
}