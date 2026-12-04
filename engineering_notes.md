# Engineering Notes

## 1. State-space model

Choose the state vector x = [i_a, omega]^T and input u = V_a.

di_a/dt = (V_a - R i_a - K_e omega) / L

domega/dt = (K_t i_a - b omega - T_L) / J

Therefore:

A = [ -R/L, -K_e/L
       K_t/J, -b/J ]

B = [1/L; 0]
C = [0, 1]
D = 0

For the nominal parameters:

A = [-4.0, -0.2; 5.0, -10.0]
B = [2.0; 0]
C = [0, 1]

## 2. PID implementation

u = Kp e + Ki integral(e) - Kd d(measured_speed)/dt

The minus sign appears because the derivative is taken on the measurement. This avoids a
large derivative impulse when the setpoint changes abruptly.

## 3. Discrete-time implementation

At fixed sample time Ts:

I[k] = I[k-1] + Ki Ts e[k]

D[k] = -Kd (y[k]-y[k-1])/Ts

u[k] = clamp(Kp e[k] + I[k] + D[k], u_min, u_max)

This project uses conditional integration: update the integrator only when the output is not
saturated, or when the error would drive the output back toward the allowed range.

## 4. Encoder speed estimate

If an encoder produces N effective counts per revolution and C counts are measured over
a window of Ts seconds:

RPM = (C / N) * (60 / Ts)

Be explicit about whether N means pulses per revolution, counts per revolution after
quadrature decoding, or counts per motor-shaft revolution after gearbox scaling.

## 5. Validation plan

- Check the open-loop model against a motor datasheet or measured response.
- Verify encoder direction and counts-per-revolution.
- Verify PWM-to-average-voltage scaling.
- Compare measured and simulated speed for the same reference and load.
- Quantify error using RMSE, steady-state error and settling time.
- Repeat at multiple loads and supply voltages.
