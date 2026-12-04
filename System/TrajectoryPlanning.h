//
// Created by louzha on 2026/12/1.
//

#ifndef ZERO_ARM_TRAJECTORYPLANNING_H
#define ZERO_ARM_TRAJECTORYPLANNING_H
#include <cstdint>
#include "StepMotor.h"
static constexpr float A_MAX=110.0f;//A_MAX = 110 °/s²
static constexpr float V_MAX=35.0f;//V_MAX = 35 °/s
//Ω：Ω 大 → 加速快、时间短、加速度大；Ω 小 → 加速慢、时间长、加速度小
static constexpr float OMG_MAX=(2.0f * A_MAX / V_MAX);//Ω = 6.28 rad/s
static constexpr float GAP_T = 0.01f;//每节拍时间10 ms
static constexpr float T1 = 2.0f * PI / OMG_MAX;//加速段+减速段1.0 s
static constexpr float S_ACC_MAX  = PI * V_MAX / OMG_MAX;//加速段+减速段时能走的最大距离17.5°

class TrajectoryPlanning {
public:
    TrajectoryPlanning();
    //Getter
    float getCount();
    float getVmax();
    float getT0();
    //Setter
    void setT0(float t);
    void updateT();
    void setVmax(float vel);
private:
    //本次运动规划的总步数
    uint32_t Step;
    //当前步
    uint32_t Count;
    //本次运动最大速度
    float Vmax;
    //本次运动匀速时间
    float T0;
    //本次运动总时间
    float T;
    //本拍目标RPM
    float targetVel;
    //本拍目标角
    float targetAngle;
    //本拍实际角
    float currentAngle;
    //上拍目标角
    float lastTargetAngle;
    //是否为首拍
    bool is_first_run;
};


#endif //ZERO_ARM_TRAJECTORYPLANNING_H
