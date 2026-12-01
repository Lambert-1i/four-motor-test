#include "chassis.h"
#include <math.h>

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

void Chassis_Init(chassis_t *ch, motor_t *m1, motor_t *m2, motor_t *m3, motor_t *m4)
{
    ch->m1 = m1; ch->m2 = m2; ch->m3 = m3; ch->m4 = m4;
    ch->cmd.vx = ch->cmd.vy = ch->cmd.w = 0.0f;
    for (int i = 0; i < 4; i++) ch->wheel_rpm[i] = 0.0f;
}

void Chassis_SetCommand(chassis_t *ch, float vx, float vy, float w)
{
    ch->cmd.vx = clampf(vx, -CHASSIS_MAX_LINEAR_V,  CHASSIS_MAX_LINEAR_V);
    ch->cmd.vy = clampf(vy, -CHASSIS_MAX_LINEAR_V,  CHASSIS_MAX_LINEAR_V);
    ch->cmd.w  = clampf(w,  -CHASSIS_MAX_ANGULAR_W, CHASSIS_MAX_ANGULAR_W);
}

// Convert m/s wheel linear speed -> motor RPM
static float wheel_mps_to_rpm(float mps) {
    return (mps / CHASSIS_WHEEL_RADIUS_M) * (60.0f / (2.0f * 3.14159265f));
}

void Chassis_Apply(chassis_t *ch)
{
    const float vx = ch->cmd.vx;
    const float vy = ch->cmd.vy;
    const float w  = ch->cmd.w;
    const float L  = CHASSIS_HALF_WHEELBASE_M;

    // Standard mecanum inverse kinematics (wheel linear speeds, m/s)
    float v_fr = vx + vy + L * w;   // front-right
    float v_fl = vx - vy - L * w;   // front-left
    float v_rl = vx - vy + L * w;   // rear-left
    float v_rr = vx + vy - L * w;   // rear-right

    float rpm[4] = {
        wheel_mps_to_rpm(v_fr),
        wheel_mps_to_rpm(v_fl),
        wheel_mps_to_rpm(v_rl),
        wheel_mps_to_rpm(v_rr),
    };

    // Uniform clamp to preserve direction if we saturate
    float maxr = 0.0f;
    for (int i = 0; i < 4; i++) if (fabsf(rpm[i]) > maxr) maxr = fabsf(rpm[i]);
    float scale = (maxr > CHASSIS_MAX_RPM) ? (CHASSIS_MAX_RPM / maxr) : 1.0f;
    for (int i = 0; i < 4; i++) ch->wheel_rpm[i] = rpm[i] * scale;

    // Push to motor setpoints. Flip sign per motor if wheel direction inverted.
    Motor_SetSpeed(ch->m1, ch->wheel_rpm[0]);  // FR
    Motor_SetSpeed(ch->m2, ch->wheel_rpm[1]);  // FL
    Motor_SetSpeed(ch->m3, ch->wheel_rpm[2]);  // RL
    Motor_SetSpeed(ch->m4, ch->wheel_rpm[3]);  // RR
}

void Chassis_Stop(chassis_t *ch)
{
    Chassis_SetCommand(ch, 0, 0, 0);
    Chassis_Apply(ch);
}

void Chassis_Update(chassis_t *ch)
{
    Motor_UpdateFeedback(ch->m1);
    Motor_UpdateFeedback(ch->m2);
    Motor_UpdateFeedback(ch->m3);
    Motor_UpdateFeedback(ch->m4);

    Motor_CalculateOutput(ch->m1);
    Motor_CalculateOutput(ch->m2);
    Motor_CalculateOutput(ch->m3);
    Motor_CalculateOutput(ch->m4);
}