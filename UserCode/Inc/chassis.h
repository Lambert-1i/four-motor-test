#ifndef CHASSIS_H
#define CHASSIS_H

#include "motor.h"

// --- Chassis geometry: EDIT THESE TO MATCH YOUR ROBOT ---
#define CHASSIS_WHEEL_RADIUS_M   0.076f   // 3508 wheel radius (m)
#define CHASSIS_HALF_WHEELBASE_M 0.280f   // (length/2 + width/2)
#define CHASSIS_MAX_LINEAR_V     4.0f     // m/s safety clamp
#define CHASSIS_MAX_ANGULAR_W    12.0f    // rad/s safety clamp
#define CHASSIS_MAX_RPM          8000.0f

// Body-frame command (SI units)
typedef struct {
    float vx;   // forward  (m/s)
    float vy;   // strafe right (m/s)
    float w;    // yaw rate (rad/s, +CCW)
} chassis_cmd_t;

typedef struct {
    motor_t *m1;  // front-right
    motor_t *m2;  // front-left
    motor_t *m3;  // rear-left
    motor_t *m4;  // rear-right
    chassis_cmd_t cmd;
    float wheel_rpm[4];   // last computed targets: [FR, FL, RL, RR]
} chassis_t;

void Chassis_Init(chassis_t *ch, motor_t *m1, motor_t *m2, motor_t *m3, motor_t *m4);
void Chassis_SetCommand(chassis_t *ch, float vx, float vy, float w);
void Chassis_Apply(chassis_t *ch);
void Chassis_Stop(chassis_t *ch);
void Chassis_Update(chassis_t *ch);   // feedback + output calc for all 4

#endif // CHASSIS_H