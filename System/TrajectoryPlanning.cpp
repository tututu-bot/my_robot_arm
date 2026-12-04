#include "TrajectoryPlanning.h"
TrajectoryPlanning::TrajectoryPlanning() {
    Step = 0U;
    Count = 0U;
    targetVel = 0.0f;
    targetAngle = 0.0f;
    currentAngle = 0.0f;
    lastTargetAngle = 0.0f;
    Vmax = V_MAX;
    T0 = 0.0f;
    T = 0.0f;
    is_first_run = true;
}
//Getter
float TrajectoryPlanning::getCount() {
    return Count;
}
float TrajectoryPlanning::getVmax() {
    return Vmax;
}
float TrajectoryPlanning::getT0() {
    return T0;
}
//Setter
void TrajectoryPlanning::setT0(float t) {
    T0 = t;
}
void TrajectoryPlanning::updateT() {
    float t1 = Step * GAP_T;
    float t2 = T1 + T0;
    if (t1 == t2) {T = t1;}
    else {T = t2;}
}
void TrajectoryPlanning::setVmax(float vel) {
    Vmax = vel;
}