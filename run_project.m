%% DC Motor Speed Control: P, PI and PID comparison
% Base MATLAB implementation. No Control System Toolbox is required.
% Run this script from the project root or from the MATLAB folder.

clear; clc; close all;

P.R = 2.0;       % Ohm
P.L = 0.5;       % H
P.J = 0.02;      % kg.m^2
P.b = 0.2;       % N.m.s
P.Kt = 0.1;      % N.m/A
P.Ke = 0.1;      % V.s/rad
P.Vmax = 24;     % V
P.Tload = 0;     % N.m, nominal load

cfg.dt = 1e-3;
cfg.Tend = 8;
cfg.stepTime = 0.1;
cfg.referenceRPM = 40;

controllers = {
    struct('name','P','Kp',3.0,'Ki',0.0,'Kd',0.0)
    struct('name','PI','Kp',5.0,'Ki',15.0,'Kd',0.0)
    struct('name','PID','Kp',5.0,'Ki',15.0,'Kd',0.025)
};

results = struct();
for k = 1:numel(controllers)
    results.(controllers{k}.name) = simulateMotor(P,cfg,controllers{k},false);
end

figure('Name','Controller comparison');
hold on; grid on;
for k = 1:numel(controllers)
    d = results.(controllers{k}.name);
    plot(d.t,d.rpm,'LineWidth',1.5,'DisplayName',controllers{k}.name);
end
yline(cfg.referenceRPM,'--','Reference');
xlabel('Time (s)'); ylabel('Speed (RPM)');
title('DC Motor Speed Response: P vs PI vs PID');
legend('Location','best');
saveas(gcf,fullfile('..','Results','controller_comparison_matlab.png'));

figure('Name','PID control effort');
d = results.PID;
plot(d.t,d.voltage,'LineWidth',1.4); grid on;
xlabel('Time (s)'); ylabel('Armature voltage (V)');
title('PID Control Effort');
saveas(gcf,fullfile('..','Results','control_effort_matlab.png'));

% Disturbance test: apply a load torque between 3 and 4 seconds.
Pdist = P;
Pdist.Tload = 0; % Time-varying load is inserted inside simulateMotor.
disturbance = simulateMotor(Pdist,cfg,controllers{3},true);
figure('Name','Disturbance rejection');
plot(disturbance.t,disturbance.rpm,'LineWidth',1.5); hold on; grid on;
yline(cfg.referenceRPM,'--','Reference');
xline(3,':','Load ON'); xline(4,':','Load OFF');
xlabel('Time (s)'); ylabel('Speed (RPM)');
title('PID Disturbance Rejection');
saveas(gcf,fullfile('..','Results','disturbance_response_matlab.png'));

fprintf('\\nController performance (computed from simulated data)\\n');
fprintf('Controller | Final RPM | Overshoot %% | 2%% settling time s | SSE %%\\n');
for k = 1:numel(controllers)
    d = results.(controllers{k}.name);
    m = performanceMetrics(d,cfg);
    fprintf('%-10s | %9.2f | %11.2f | %18.3f | %6.2f\\n', ...
        controllers{k}.name,m.finalRPM,m.overshootPct,m.settlingTime,m.ssePct);
end
disp('Simulation complete. See the Results folder for plots.');

function out = simulateMotor(P,cfg,C,withDisturbance)
    dt = cfg.dt;
    t = (0:dt:cfg.Tend)';
    n = numel(t);
    x = zeros(2,1); % x(1)=armature current (A), x(2)=angular speed (rad/s)
    integralError = 0;
    previousSpeed = 0;
    rpm = zeros(n,1); voltage = zeros(n,1); ref = zeros(n,1);
    current = zeros(n,1); omega = zeros(n,1);

    for q = 1:n
        if t(q) >= cfg.stepTime
            ref(q) = cfg.referenceRPM*2*pi/60;
        end
        errorNow = ref(q)-x(2);
        derivativeOnMeasurement = -(x(2)-previousSpeed)/dt;
        rawVoltage = C.Kp*errorNow + C.Ki*integralError + ...
                     C.Kd*derivativeOnMeasurement;
        u = min(max(rawVoltage,0),P.Vmax);

        % Conditional integration anti-windup.
        if (rawVoltage > 0 && rawVoltage < P.Vmax) || ...
           (rawVoltage >= P.Vmax && errorNow < 0) || ...
           (rawVoltage <= 0 && errorNow > 0)
            integralError = integralError + errorNow*dt;
        end

        loadTorque = P.Tload;
        if withDisturbance && t(q) >= 3 && t(q) < 4
            loadTorque = 0.012;
        end

        % Fourth-order Runge-Kutta integration of motor electrical/mechanical states.
        f = @(z) [(u-P.R*z(1)-P.Ke*z(2))/P.L; ...
                  (P.Kt*z(1)-P.b*z(2)-loadTorque)/P.J];
        k1=f(x); k2=f(x+0.5*dt*k1);
        k3=f(x+0.5*dt*k2); k4=f(x+dt*k3);
        x = x + (dt/6)*(k1+2*k2+2*k3+k4);

        previousSpeed = x(2);
        current(q)=x(1); omega(q)=x(2);
        voltage(q)=u; rpm(q)=x(2)*60/(2*pi);
    end
    out.t=t; out.rpm=rpm; out.omega=omega; out.current=current;
    out.voltage=voltage; out.referenceRPM=ref*60/(2*pi);
end

function m = performanceMetrics(d,cfg)
    active = d.t >= cfg.stepTime;
    lastSamples = max(1,numel(d.rpm)-499):numel(d.rpm);
    finalRPM = mean(d.rpm(lastSamples));
    activeRPM = d.rpm(active);
    activeTime = d.t(active);
    peakRPM = max(activeRPM);
    m.finalRPM = finalRPM;
    m.overshootPct = max(0,(peakRPM-cfg.referenceRPM)/cfg.referenceRPM*100);
    m.ssePct = abs(cfg.referenceRPM-finalRPM)/cfg.referenceRPM*100;
    band = 0.02*cfg.referenceRPM;
    outside = find(abs(activeRPM-cfg.referenceRPM)>band);
    if isempty(outside)
        m.settlingTime = 0;
    elseif outside(end)==numel(activeTime)
        m.settlingTime = NaN;
    else
        m.settlingTime = activeTime(outside(end)+1)-cfg.stepTime;
    end
end
