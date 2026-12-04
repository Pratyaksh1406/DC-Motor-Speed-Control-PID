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
