/*
 * Portable discrete PID controller core for a DC motor speed loop.
 * Hardware-specific encoder and PWM functions are intentionally abstract.
 * Adapt timer, GPIO, encoder polarity, PWM frequency and safety limits
 * to the target MCU and motor driver before connecting real hardware.
 */
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float kp, ki, kd;
    float sample_time_s;
    float integrator;
    float previous_measurement;
    float output_min, output_max;
} PID_t;

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float Ts, float out_min, float out_max) {
    pid->kp = kp; pid->ki = ki; pid->kd = kd;
    pid->sample_time_s = Ts;
    pid->integrator = 0.0f;
    pid->previous_measurement = 0.0f;
    pid->output_min = out_min;
    pid->output_max = out_max;
}

/* Derivative is taken on measurement to avoid setpoint kick.
 * Conditional integration provides basic anti-windup.
 */
float PID_Update(PID_t *pid, float setpoint, float measurement) {
    const float Ts = pid->sample_time_s;
    const float error = setpoint - measurement;
    const float d_measurement =
        (measurement - pid->previous_measurement) / Ts;
    const float raw = pid->kp * error + pid->integrator
                    - pid->kd * d_measurement;
    const float output = clampf(raw, pid->output_min, pid->output_max);

    if ((raw > pid->output_min && raw < pid->output_max) ||
        (raw >= pid->output_max && error < 0.0f) ||
        (raw <= pid->output_min && error > 0.0f)) {
        pid->integrator += pid->ki * error * Ts;
    }

    pid->previous_measurement = measurement;
    return output;
}

/* Example integration sketch (replace with MCU HAL functions):
 *
 * PID_t speed_pid;
 * PID_Init(&speed_pid, 8.0f, 20.0f, 0.1f, 0.001f, 0.0f, 24.0f);
 *
 * In a fixed 1 kHz timer task:
 *   float measured_rpm = Encoder_GetRPM();
 *   float measured_rad_s = measured_rpm * 0.104719755f;
 *   float command_volts = PID_Update(&speed_pid, reference_rad_s,
 *                                    measured_rad_s);
 *   uint16_t pwm = (uint16_t)(command_volts / 24.0f * PWM_MAX);
 *   MotorDriver_SetPWM(pwm);
 *
 * Add current limiting, emergency stop, watchdog and safe startup logic
 * before real hardware operation. Never exceed motor-driver ratings.
 */
