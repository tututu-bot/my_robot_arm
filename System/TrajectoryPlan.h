#ifndef ZERO_ARM_TRAJECTORYPLAN_H
#define ZERO_ARM_TRAJECTORYPLAN_H
#include <stdint.h>
#include "Step_Motor.h"

typedef struct {
    float D;//总路程
    float T;//总花费时间
    uint16_t n;//直线插补分段数
    uint16_t n_acc;//加速/减速占分段数
    uint16_t n_const;//匀速占分段数
    float Ts;//每段时间
    float v_max;//最大速度
    float acc;//加速度
    uint8_t dir;//方向
}TrajPlan;
typedef struct {
    float acc;//加速度
    uint16_t curSegment;//当前段数
    float curVel;//当前速度
    float curD;//当前位置
    float endD;//结束位置
    float endVel;//结束速度
}TrajSegment;
void TrajPlan_Init(TrajPlan *plan,float D,float v_max,uint8_t dir);
void TrajPlan_AccControl(TrajPlan *trajPlan,Motor *motor);
void TrajPlan_ConstControl(TrajPlan *trajPlan,Motor *motor);
void TrajPlan_DecControl(TrajPlan *trajPlan,Motor *motor);
#endif //ZERO_ARM_TRAJECTORYPLAN_H
