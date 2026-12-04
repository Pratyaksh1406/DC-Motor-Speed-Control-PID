# DC Motor Speed Control Using PID

A reproducible control-systems portfolio project demonstrating mathematical modeling,
closed-loop speed control, P/PI/PID comparison, disturbance rejection, Simulink modeling,
and a portable embedded-C PID implementation.

## Project objectives

- Derive the voltage-to-speed model of a brushed DC motor.
- Compare P, PI and PID feedback controllers.
- Enforce a 0–24 V actuator limit and implement conditional-integration anti-windup.
- Evaluate tracking and disturbance rejection.
- Show how the controller can be transferred to a microcontroller implementation.

## Repository structure

```text
01-DC-Motor-PID-Control/
├── MATLAB/
│   ├── run_project.m
│   └── transfer_function_analysis.m
├── Simulink/
│   └── build_simulink_model.m
├── Embedded/
│   ├── pid_controller.c
│   └── pid_controller.h
├── Results/
│   ├── controller_comparison.png
│   ├── disturbance_response.png
│   └── control_effort.png
├── Docs/
│   └── engineering_notes.md
└── README.md
```

## Motor model

Electrical dynamics:

\[
V_a = L\frac{di_a}{dt} + R i_a + K_e\omega
\]

Mechanical dynamics:

\[
J\frac{d\omega}{dt} + b\omega = K_t i_a - T_L
\]

Voltage-to-angular-speed transfer function:

\[
G(s)=\frac{\Omega(s)}{V_a(s)} =
\frac{K_t}{(Js+b)(Ls+R)+K_eK_t}
\]

### Simulation parameters

| Parameter | Value | Unit |
|---|---:|---|
| Armature resistance, R | 2.0 | Ω |
| Armature inductance, L | 0.5 | H |
| Rotor inertia, J | 0.02 | kg·m² |
| Viscous friction, b | 0.2 | N·m·s/rad |
| Torque constant, Kt | 0.1 | N·m/A |
| Back-EMF constant, Ke | 0.1 | V·s/rad |
| Voltage limit | 0–24 | V |
| Reference speed | 40 | RPM |
| Simulation step | 0.001 | s |

These are illustrative parameters selected for a numerical exercise. They are not tied to a real motor datasheet.

## Controller gains

| Controller | Kp | Ki | Kd |
|---|---:|---:|---:|
| P | 3.0 | 0 | 0 |
| PI | 5.0 | 15.0 | 0 |
| PID | 8.0 | 20.0 | 0.1 |

The derivative is applied to the measured speed rather than the reference to reduce derivative kick.
The integral term uses conditional integration to reduce windup when the voltage command saturates.

## How to run

### MATLAB (Base MATLAB)

1. Clone/download this repository.
2. Open MATLAB and set the current folder to `MATLAB`.
3. Run:

```matlab
run_project
```

The main simulation uses base MATLAB and a fourth-order Runge–Kutta numerical integrator.
It does not require Control System Toolbox.

For optional transfer-function and step-response analysis, run `transfer_function_analysis.m`;
that file requires Control System Toolbox.

### Simulink

1. Open the `Simulink` folder in MATLAB.
2. Run `build_simulink_model.m`.
3. The script creates `dc_motor_pid_control.slx` using standard Simulink blocks.
4. Run the generated model and inspect the Scope.

The Simulink model uses a linear transfer-function plant. The MATLAB main simulation is the
more complete reference implementation because it includes current state, time-varying load
torque and conditional anti-windup.

### Embedded C

`Embedded/pid_controller.c` contains a portable PID core. It does not call a vendor HAL.
Connect its input to a measured encoder speed and its output to a PWM scaling function in
your target MCU project. Select a fixed-rate timer interrupt/task matching `sample_time_s`.

**Hardware safety:** verify motor voltage/current ratings, driver limits, encoder scaling,
PWM polarity and emergency-stop behavior before connecting hardware. Start with a low
voltage/current-limited supply and an unloaded motor. Simulation values are not hardware
commissioning instructions.

## Simulation results

The following plots are included as representative numerical results generated from the
same model and controller settings. Run the MATLAB script to generate MATLAB-native figures.

![Controller comparison](Results/controller_comparison.png)

![Disturbance rejection](Results/disturbance_response.png)

![Control effort](Results/control_effort.png)

### Performance summary

| Controller | Final speed (RPM) | Overshoot (%) | Settling time (±2%) | Steady-state error (%) |
|---|---:|---:|---:|---:|
| P | 16.90 | 0.00 | Not settled | 57.75 |
| PI | 40.00 | 0.00 | 1.194 | 0.00 |
| PID | 40.00 | 0.00 | 1.563 | 0.00 |
*Settling time is measured after the 0.1 s reference step using a ±2% band. Values are from the included numerical preview; run `run_project.m` to reproduce using MATLAB.*

## Engineering discussion

- P control can leave steady-state error under load.
- Integral action helps remove steady-state error but can increase overshoot and slow recovery.
- Derivative action can improve damping, but it is sensitive to measurement noise.
- Output saturation models a finite motor-driver voltage.
- Conditional integration is a simple anti-windup strategy, not a substitute for full actuator
  and current-limit protection.
- A real motor model should be identified from its datasheet or measured step/current response.

## Interview talking points

1. Why does a DC motor have both electrical and mechanical dynamics?
2. What does back EMF do?
3. Why can P control have steady-state error?
4. What is integral windup and how is it mitigated here?
5. Why is derivative taken on measurement?
6. How would you measure RPM from encoder pulses?
7. Why must a digital PID use a fixed sample period?
8. What changes when the motor driver saturates?
9. How would you validate the model against hardware data?
10. What additional protections are needed in a real embedded motor controller?

## Limitations and next improvements

- The Simulink model uses a transfer-function approximation and does not include a separate
  current measurement or time-varying load torque subsystem.
- The C file is a portable controller core, not a complete board-specific firmware project.
- No real motor hardware measurements are claimed.
- Useful next steps: add encoder quantization/noise, current limiting, PWM dead zone,
  parameter identification, and hardware-in-the-loop validation.

## License

MIT License — add your name and year if you publish this repository under that license.
