#include "motor.h"
#include "main.h"
#include <stddef.h> 

// Initialize the motor controller
void Motor_Init(motor_t *motor, const motor_measure_t *measure_ptr)
{
    // 1. Link the CAN feedback data
    motor->measure = measure_ptr;
    
    // 2. Set initial state
    motor->speed_set = 0.0f;
    motor->current_speed = 0.0f;
    motor->give_current = 0;
    
    // 3. Set tuning parameters
    motor->Kff = MOTOR_DEFAULT_KFF;
    motor->filter_alpha = MOTOR_FILTER_ALPHA;
    
    // 4. Initialize PID
    const fp32 pid_params[3] = { MOTOR_DEFAULT_KP, MOTOR_DEFAULT_KI, MOTOR_DEFAULT_KD };
    PID_init(&motor->speed_pid, PID_POSITION, pid_params, MOTOR_MAX_OUT, MOTOR_MAX_IOUT);
}

// Update the filtered feedback
void Motor_UpdateFeedback(motor_t *motor)
{
    if (motor->measure->last_update_ms == 0) return;   // no frame yet
    float raw_rpm = (float)motor->measure->speed_rpm;
    motor->current_speed = (motor->filter_alpha * raw_rpm) + ((1.0f - motor->filter_alpha) * motor->current_speed);
}

// Calculate PID + Feedforward
void Motor_CalculateOutput(motor_t *motor)
{
    // Safety: no fresh feedback yet, or none in the last 100 ms
    // → drop to 0 and keep the integrator clear.
    uint32_t last = motor->measure->last_update_ms;
    if (last == 0 || (HAL_GetTick() - last) > 100)
    {
        PID_clear(&motor->speed_pid);
        motor->give_current = 0;
        return;
    }

    // 1. Feedforward
    float ff_output = motor->Kff * motor->speed_set;
    
    // 2. PID
    PID_calc(&motor->speed_pid, motor->current_speed, motor->speed_set);
    
    // 3. Combine and Clamp
    float total_output = ff_output + motor->speed_pid.out;
    
    if (total_output > MOTOR_MAX_OUT) total_output = MOTOR_MAX_OUT;
    if (total_output < -MOTOR_MAX_OUT) total_output = -MOTOR_MAX_OUT;
    
    // 4. Assign output
    motor->give_current = (int16_t)total_output;
}

// Helper to change speed
void Motor_SetSpeed(motor_t *motor, float target_rpm)
{
    motor->speed_set = target_rpm;
}