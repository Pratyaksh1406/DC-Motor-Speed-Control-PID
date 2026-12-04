#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H
#include <stdint.h>
typedef struct {
    float kp, ki, kd, sample_time_s, integrator, previous_measurement;
    float output_min, output_max;
} PID_t;
void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float Ts, float out_min, float out_max);
float PID_Update(PID_t *pid, float setpoint, float measurement);
#endif
