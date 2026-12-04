#ifndef ZERO_ARM_STEP_MOTOR_H
#define ZERO_ARM_STEP_MOTOR_H
#include <stdbool.h>
#include "pid.h"
#include "main.h"

typedef struct {
    uint8_t address;
    float reductionRatio;
    float currentAngle;
    float targetAngle;
    float minAngle;
    float maxAngle;
    PID_t anglePID;
    bool enable;
    uint32_t status;
}Motor;
void Motor_Init(Motor *self, uint8_t addr);
void setCurrentAngle(Motor *self, float currentAngle);
void setTargetAngle(Motor *self, float targetAngle);
void setReductionRatio(Motor *self, float reductionRatio);
void enableMotor(Motor *self);
void disableMotor(Motor *self);
float readCurrentAngle(Motor *self);
void moveAngle(Motor *self, float angle, float maxVel);
void zeroAngle(Motor *self);      /* 把当前位置设为零点 */
void stopMotor(Motor *self);      /* 立即停止 */
void moveToAngle(Motor *self, uint8_t dir, float angle);

#endif //ZERO_ARM_STEP_MOTOR_H
