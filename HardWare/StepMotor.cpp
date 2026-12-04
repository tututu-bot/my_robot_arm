//
// Created by louzha on 2026/12/1.
//
#include "StepMotor.h"
#include "can.h"
#include <cmath>
#include "Emm_V5.h"
#include "TrajectoryPlanning.h"

StepMotor::StepMotor(uint8_t address,float decRatio) {
    addr = address;
    ratio = decRatio;
    currentAngle = 0.0f;
    targetAngle = 0.0f;
    targetRPM = 0.0f;
    PID_t anglePid;
    anglePID = anglePid;
}

void StepMotor::motorEnable(){
    Emm_V5_En_Control(addr, true, false);
}

void StepMotor::motorDisable(){
    Emm_V5_En_Control(addr, false, false);
}

void StepMotor::posControl(uint16_t Vel,uint8_t Acc,float Rad,uint8_t RaF,uint8_t Syn) {
    {
        uint8_t Data[16]={0};

        if (Vel>1000)
        {
            Vel = 1000;
        }

        //获取减速比系数


        //方向
        uint8_t Dir = (Rad >= 0.0f) ? CW : CCW;

        float absRad = fabsf(Rad);
        float ClkFloat = absRad * ratio*3200.0f/(2.0f*PI);

        uint32_t Clk = (uint32_t)(ClkFloat + 0.5f);

        Data[0]=addr;
        Data[1]=0xFD;
        Data[2]=Dir;
        Data[3]=(uint8_t)(Vel>>8);
        Data[4]=(uint8_t)(Vel>>0);
        Data[5]=Acc;
        Data[6]=(uint8_t)(Clk >> 24);
        Data[7]=(uint8_t)(Clk >> 16);
        Data[8]=(uint8_t)(Clk >> 8);
        Data[9]=(uint8_t)(Clk >> 0);
        Data[10]=RaF;
        Data[11]=Syn;
        Data[12]=0x6B;
        can_SendCmd(Data,13);
    }
}

/**
 * 位置模式
 * @param Speed 目标速度，正负表示方向，绝对值范围0~100.0
 * @param Acc 加速度，0～255, 0为直接启动
 */
void StepMotor::velControl(float Speed, uint8_t Acc){
    //方向
    uint8_t dir = (Speed >= 0.0f) ? 0x01 : 0x00;
    float absSpeed = fabsf(Speed);
    float rpmFloat = absSpeed * ratio;
    //限制最大转速
    const uint16_t MAX_RPM = 1000;
    if (rpmFloat > MAX_RPM){
        rpmFloat = MAX_RPM;
    }
    //四舍五入转换为整数
    uint16_t Rpm = (uint16_t)(rpmFloat + 0.5f);
    const uint16_t RPM_DEADBAND = 2;
    if (Rpm <= RPM_DEADBAND){
        Rpm=0;
    }
    uint8_t Data[16] = {0};
    Data[0] =  addr;                       // 地址
    Data[1] =  0xF6;                       // 功能码
    Data[2] =  dir;                        // 方向
    Data[3] = (uint8_t)((Rpm >> 8) & 0xFF);  // 高字节
    Data[4] = (uint8_t)(Rpm & 0xFF);         // 低字节
    Data[5] = Acc;
    Data[6] =  0x00;                        // 多机同步运动标志
    Data[7] =  0x6B;                       // 校验字节
    can_SendCmd(Data, 8);
}

float StepMotor::readAngle() {
    int32_t raw;
    float angle = 0.0f;
    can.rxFrameFlag = false;
    Emm_V5_Read_Sys_Params(addr, S_CPOS);
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 100U){
        if (can.rxFrameFlag){
            can.rxFrameFlag = false;
            if (((can.CAN_RxMsg.ExtId >> 8) & 0xFFU) == addr && can.rxData[0] == 0x36U){
                raw = ((int32_t)can.rxData[2] << 24) |
                      ((int32_t)can.rxData[3] << 16) |
                      ((int32_t)can.rxData[4] << 8)  |
                      ((int32_t)can.rxData[5]);
                if (can.rxData[1] != 0U) { raw = -raw; }
                angle = (float)raw * 360.0f / 65536.0f / ratio;
                currentAngle = angle;
                return angle;
            }
        }
    }
    return currentAngle;
}

void StepMotor::moveAngle(float Angle) {
    TrajectoryPlanning tp = TrajectoryPlanning();
    float S = Angle - currentAngle;
    float moveAngle = fabsf(S);
    //情况1:不移动
    if (moveAngle < 0.01f) { return; }
    if (moveAngle > S_ACC_MAX) {//情况2:加速、匀速、减速
        //算T
        float T0 = (moveAngle - S_ACC_MAX)/tp.getVmax();
        tp.setT0(T0);
        tp.updateT();
        //算step
        //for执行每节拍
            //算targetVel
            //算targetAngle
            //velControl(targetVel+pid.out,0)
    }else {//情况3:加速、减速
        tp.setVmax(moveAngle * OMG_MAX / PI);
        tp.setT0(0.0f);
        tp.updateT();
    }
}
//posControl 到达绝对角度
void StepMotor::movePosAngle(float Angle){
    float cur = readAngle();
    float delta = Angle - cur;
    if (fabsf(delta) < 0.01f) { return; }
    float rad = delta * PI / 180.0f;
    posControl(500, 10, rad, 0, 0);
}