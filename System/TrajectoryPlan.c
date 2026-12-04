#include "TrajectoryPlan.h"

#include <math.h>

#include "Emm_V5.h"
#include "Step_Motor.h"

void TrajPlan_Init(TrajPlan *plan,float D,float v_max,uint8_t dir) {
    plan->D = D;
    plan->v_max = v_max;
    plan->T = D / (v_max * 0.75f);
    plan->n = (uint16_t)(plan->T / 0.02f + 0.5f);
    plan->Ts = plan->T / (float)plan->n;
    plan->n_acc = plan->n / 4;
    if (plan->n_acc < 1U) { plan->n_acc = 1U; }
    plan->n_const = plan->n - 2 * plan->n_acc;
    float Ta = (float)plan->n_acc * plan->Ts;
    plan->acc = plan->D / (Ta * (plan->T - Ta));
    plan->dir = dir;
}
//加速阶段
void TrajPlan_AccControl(TrajPlan *trajPlan,Motor *motor) {
    float startAngle = motor->currentAngle;
    float sign = (trajPlan->dir == CW) ? 1.0f : -1.0f;
    for (uint8_t i = 1; i <= trajPlan->n_acc;i++) {
        float t0 = (float)(i - 1) * trajPlan->Ts;     /* 段起点时刻 */
        float t1 = (float)i * trajPlan->Ts;     /* 段终点时刻 */
        TrajSegment s;
        s.curSegment = i;
        s.curD = 0.5f * trajPlan->acc * t0 * t0;
        s.endD = 0.5f * trajPlan->acc * t1 * t1;
        s.curVel = trajPlan->acc * t0;
        s.endVel = trajPlan->acc * t1;
        motor->targetAngle = startAngle + sign * s.endD;
        motor->currentAngle = readCurrentAngle(motor);
        motor->anglePID.Target = motor->targetAngle;
        motor->anglePID.Actual = motor->currentAngle;
        PID_Update(&motor->anglePID);
        float v_cmd = sign * s.endVel + motor->anglePID.Out;
        uint16_t vel = (uint16_t)(fabsf(v_cmd) / 6.0f * motor->reductionRatio * 10.0f);
        if (vel == 0U) { vel = 1U; }
        uint8_t acc_level = (uint8_t)(100.0f / trajPlan->T);
        if (acc_level < 60U)  { acc_level = 60U;  }
        if (acc_level > 255U) { acc_level = 255U; }
        uint8_t d = (v_cmd < 0.0f) ? CCW : CW;
        Emm_V5_Vel_Control(motor->address,d,vel,acc_level,false);
        HAL_Delay((uint32_t)(trajPlan->Ts * 1000.0f));
    }
}
//匀速阶段
void TrajPlan_ConstControl(TrajPlan *trajPlan,Motor *motor) {
    float Ta = (float)trajPlan->n_acc * trajPlan->Ts;
    float D_acc = 0.5f * trajPlan->acc * Ta * Ta;
    float sign = (trajPlan->dir == CW) ? 1.0f : -1.0f;
    float startAngle = motor->currentAngle - sign * D_acc;
    for (uint8_t i = 1; i <= trajPlan->n_const;i++) {
        float t0 = (float)(i - 1) * trajPlan->Ts;     /* 段起点时刻 */
        float t1 = (float)i * trajPlan->Ts;     /* 段终点时刻 */
        TrajSegment s;
        s.curSegment = trajPlan->n_acc + i;
        s.curD = D_acc + trajPlan->v_max * t0;
        s.endD = D_acc + trajPlan->v_max * t1;
        s.curVel = trajPlan->v_max;
        s.endVel = trajPlan->v_max;
        motor->targetAngle = startAngle + sign * s.endD;
        motor->currentAngle = readCurrentAngle(motor);
        motor->anglePID.Target = motor->targetAngle;
        motor->anglePID.Actual = motor->currentAngle;
        PID_Update(&motor->anglePID);
        float v_cmd = sign * s.endVel + motor->anglePID.Out;
        uint16_t vel = (uint16_t)(fabsf(v_cmd) / 6.0f * motor->reductionRatio * 10.0f);
        if (vel == 0U) { vel = 1U; }
        uint8_t acc_level = (uint8_t)(100.0f / trajPlan->T);
        if (acc_level < 60U)  { acc_level = 60U;  }
        if (acc_level > 255U) { acc_level = 255U; }
        uint8_t d = (v_cmd < 0.0f) ? CCW : CW;
        Emm_V5_Vel_Control(motor->address,d,vel,acc_level,false);
        HAL_Delay((uint32_t)(trajPlan->Ts * 1000.0f));
    }
}
//减速阶段
void TrajPlan_DecControl(TrajPlan *trajPlan,Motor *motor) {
    float sign = (trajPlan->dir == CW) ? 1.0f : -1.0f;
    float Td = (float)trajPlan->n_acc * trajPlan->Ts;
    float D_before = trajPlan->D - 0.5f * trajPlan->acc * Td * Td;
    float startAngle = motor->currentAngle - sign * D_before;
    for (uint16_t i = 1; i <= trajPlan->n_acc; i++) {
        float t0 = (float)(i - 1) * trajPlan->Ts;     /* 段起点时刻 */
        float t1 = (float)i * trajPlan->Ts;     /* 段终点时刻 */
        TrajSegment s;
        s.curSegment = trajPlan->n_acc + trajPlan->n_const + i;
        s.curD = D_before + trajPlan->v_max * t0 - 0.5f * trajPlan->acc * t0 * t0;
        s.endD = D_before + trajPlan->v_max * t1 - 0.5f * trajPlan->acc * t1 * t1;
        s.curVel = trajPlan->v_max - trajPlan->acc * t0;
        s.endVel = trajPlan->v_max - trajPlan->acc * t1;
        motor->targetAngle  = startAngle + sign * s.endD;
        motor->currentAngle = readCurrentAngle(motor);
        motor->anglePID.Target = motor->targetAngle;
        motor->anglePID.Actual = motor->currentAngle;
        PID_Update(&motor->anglePID);
        float v_cmd = sign * s.endVel + motor->anglePID.Out;
        uint16_t vel = (uint16_t)(fabsf(v_cmd) / 6.0f * motor->reductionRatio * 10.0f);
        if (vel == 0U) { vel = 1U; }
        uint8_t acc_level = (uint8_t)(100.0f / trajPlan->T);
        if (acc_level < 60U)  { acc_level = 60U;  }
        if (acc_level > 255U) { acc_level = 255U; }
        uint8_t d = (v_cmd < 0.0f) ? CCW : CW;
        Emm_V5_Vel_Control(motor->address,d,vel,acc_level,false);
        HAL_Delay((uint32_t)(trajPlan->Ts * 1000.0f));
    }
}