%% Build a basic Simulink closed-loop DC motor model
% Requires Simulink. The model uses standard library blocks.
% Run this script from the Simulink folder.
model = 'dc_motor_pid_control';
if bdIsLoaded(model), close_system(model,0); end
new_system(model); open_system(model);

% Motor transfer function: omega(s)/V(s) = Kt / (a2*s^2+a1*s+a0)
J=0.02; b=0.2; Kt=0.1; Ke=0.1; R=2; L=0.5;
num = Kt;
den = [J*L, J*R+b*L, b*R+Ke*Kt];

add_block('simulink/Sources/Step',[model '/Speed Reference'], ...
    'Time','0.1','Before','0','After','40*2*pi/60', ...
    'Position',[30 90 75 120]);
add_block('simulink/Math Operations/Sum',[model '/Error'], ...
    'Inputs','+-','Position',[125 90 150 125]);
add_block('simulink/Continuous/PID Controller',[model '/PID'], ...
    'P','8','I','20','D','0.1','Position',[195 85 270 130]);
add_block('simulink/Discontinuities/Saturation',[model '/Voltage Saturation'], ...
    'UpperLimit','24','LowerLimit','0','Position',[315 90 355 125]);
add_block('simulink/Continuous/Transfer Fcn',[model '/DC Motor'], ...
    'Numerator',mat2str(num),'Denominator',mat2str(den), ...
    'Position',[405 90 495 125]);
add_block('simulink/Signal Routing/Mux',[model '/Mux'], ...
    'Inputs','2','Position',[550 70 555 145]);
add_block('simulink/Sinks/Scope',[model '/Scope'], ...
    'Position',[610 85 645 125]);
add_block('simulink/Sinks/To Workspace',[model '/Speed To Workspace'], ...
    'VariableName','motor_speed_rad_s','SaveFormat','Timeseries', ...
    'Position',[550 180 650 210]);

add_line(model,'Speed Reference/1','Error/1');
add_line(model,'DC Motor/1','Error/2');
add_line(model,'Error/1','PID/1');
add_line(model,'PID/1','Voltage Saturation/1');
add_line(model,'Voltage Saturation/1','DC Motor/1');
add_line(model,'Speed Reference/1','Mux/1');
add_line(model,'DC Motor/1','Mux/2');
add_line(model,'Mux/1','Scope/1');
add_line(model,'DC Motor/1','Speed To Workspace/1');

set_param(model,'StopTime','8');
save_system(model);
disp(['Created ',model,'.slx. Reference and motor output are in rad/s.']);
