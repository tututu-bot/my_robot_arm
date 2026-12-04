#include "MotorCmd.h"
#include "usart.h"
#include <cstdio>
#include <cstring>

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

/* ---------- 非阻塞读一个字节 ---------- */
static int MotorCmd_ReadChar(void){
    if ((huart1.Instance->SR & USART_SR_RXNE) == 0U) { return -1; }
    return (int)(huart1.Instance->DR & 0xFFU);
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

void MotorCmdHandler(void){
    static char     s_line[64];
    static uint16_t s_len = 0U;

    int c = MotorCmd_ReadChar();
    if (c < 0) { return; }

    if (c != '\r' && c != '\n'){
        if (s_len < (uint16_t)(sizeof(s_line) - 1U)) { s_line[s_len++] = (char)c; }
        return;
    }

    if (s_len == 0U) { return; }

    s_line[s_len] = '\0';
    s_len = 0U;

    MotorCmdItem item;
    memset(&item, 0, sizeof(item));

    if (sscanf(s_line, "%19s", item.name) != 1) { return; }

    const char *p = s_line + strlen(item.name);
    while (*p == ' ') { p++; }
    strncpy(item.args, p, sizeof(item.args) - 1U);

    for (int i = 0; motor_cmd_table[i].name != NULL; i++){
        if (strcmp(item.name, motor_cmd_table[i].name) == 0){
            (void)motor_cmd_table[i].handler(&item);
            return;
        }
    }
    printf("ERR: unknown \"%s\"\r\n", item.name);
}