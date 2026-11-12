#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "pid.h"
#include "CAN_receive.h"

// --- Define your tuning constants here ---
#define MOTOR_DEFAULT_KP       1.95f
#define MOTOR_DEFAULT_KI       0.1f
#define MOTOR_DEFAULT_KD       0.07f
#define MOTOR_DEFAULT_KFF      1.0f
#define MOTOR_MAX_OUT          16000.0f
#define MOTOR_MAX_IOUT         8000.0f
#define MOTOR_FILTER_ALPHA     0.10f

// The "Class" (Struct)
typedef struct {
    // Hardware link
    const motor_measure_t *measure; 
    
    // Control variables
    float speed_set;          // Target speed
    float current_speed;      // Filtered actual speed
    int16_t give_current;     // Output to send to CAN
    
    // Tuning gains
    float Kff;
    float filter_alpha;
    
    // State
    pid_type_def speed_pid;
} motor_t;

// --- Public Functions ---

// Initialize the motor controller
void Motor_Init(motor_t *motor, const motor_measure_t *measure_ptr);

// Update the filtered feedback from CAN
void Motor_UpdateFeedback(motor_t *motor);

// Calculate PID + Feedforward and assign the output current
void Motor_CalculateOutput(motor_t *motor);

// Set a new target speed
void Motor_SetSpeed(motor_t *motor, float target_rpm);

#endif // MOTOR_H