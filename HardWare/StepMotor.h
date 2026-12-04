//
// Created by louzha on 2026/12/1.
//

#ifndef ZERO_ARM_STEPMOTOR_H
#define ZERO_ARM_STEPMOTOR_H
#include <cstdint>
#include "pid.h"

static constexpr float PI = 3.14159265358979323846f;

class StepMotor {
private:
    //地址
    uint8_t addr;
    //减速比
    float ratio;
    //当前角度
    float currentAngle;
    //目标角度
    float targetAngle;
    //目标速度
    float targetRPM;
    //pid结构体
    PID_t anglePID;
public:
    StepMotor(uint8_t address,float decRatio);
    //电机使能
    void motorEnable();
    //电机失能
    void motorDisable();
    uint8_t getAddr() const { return addr; }
    //位置模式
    void posControl(uint16_t Vel,uint8_t Acc,float Rad,uint8_t RaF,uint8_t Syn);
    //速度模式
    void velControl(float Speed,uint8_t Acc);
    //读取当前位置
    float readAngle();
    void moveAngle(float Angle);
    //posControl到达绝对角度
    void movePosAngle(float Angle);
};

#endif //ZERO_ARM_STEPMOTOR_H
