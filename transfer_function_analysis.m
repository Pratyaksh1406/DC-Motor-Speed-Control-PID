%% Optional transfer-function analysis (Control System Toolbox required)
clear; clc; close all;
J=0.02; b=0.2; Kt=0.1; Ke=0.1; R=2; L=0.5;
s=tf('s');
G = Kt/((J*s+b)*(L*s+R)+Ke*Kt);
disp('Voltage-to-angular-speed transfer function:'); G
figure; step(G); grid on; title('Open-loop DC motor step response');
