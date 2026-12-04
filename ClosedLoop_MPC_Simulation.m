clc;
clear;
close all;

%% 1. Develop and Scale MPC Model

run('MPC_Model_Development.m');

run('Scaled_MPC_Model_Development.m');

clear MPC_Step;

%% 2. Hydraulic Plant Parameters

rho = 1000;
L   = 50;
Dp  = 0.05;
Ap  = pi*Dp^2/4;

Ih = rho*L/Ap;
Ch = 1e-7;

a  = 4e5;
b  = 2e10;
Rh = 1e10;
Pr = 0;

%% 3. Simulation Configuration

Ts = 0.05;
Tend = 40;

t = 0:Ts:Tend;
n = length(t);

% Initial conditions
Q = 1e-3;
P = 166e3;
N = 0.7;

% Demand disturbance
Qd_initial = 1e-3;
Qd_final   = 1.2e-3;
disturbance_time = 10;

%% 4. Initialize History

Q_history  = zeros(1,n);
P_history  = zeros(1,n);
N_history  = zeros(1,n);
Qd_history = zeros(1,n);

Q_history(1) = Q;
P_history(1) = P;
N_history(1) = N;
Qd_history(1) = Qd_initial;

%% 5. Closed-Loop Simulation

for k = 1:n-1

    % Apply demand disturbance
    if t(k) >= disturbance_time
        Qd = Qd_final;
    else
        Qd = Qd_initial;
    end

    % MPC controller
    [N_cmd,info] = MPC_Step( ...
        Q,P,Qd,N,A_m,B_m,E_m);

    % Apply pump command
    N = N_cmd;

    % Nonlinear hydraulic plant
    plant = @(time,x) [
        (a*N^2 - b*x(1)^2 ...
        - (x(2)-Pr) ...
        - Rh*x(1)*abs(x(1)))/Ih;

        (x(1)-Qd)/Ch
    ];

    % Integrate plant over one sampling interval
    [~,X] = ode45(plant,[t(k) t(k+1)],[Q;P]);

    % Update states
    Q = X(end,1);
    P = X(end,2);

    % Store results
    Q_history(k+1)  = Q;
    P_history(k+1)  = P;
    N_history(k+1)  = N;
    Qd_history(k+1) = Qd;

end

%% 6. Plot Results

figure;

subplot(3,1,1);

plot(t,P_history/1000,'LineWidth',1.5);
yline(166,'--r','Pressure Setpoint');

ylabel('Pressure (kPa)');
title('Closed-Loop MPC: Pressure Response');
grid on;


subplot(3,1,2);

plot(t,Q_history*1000,'LineWidth',1.5);
hold on;

plot(t,Qd_history*1000,'--r','LineWidth',1.2);

ylabel('Flow (L/s)');
xlabel('Time (s)');

legend('Actual Flow','Demand Flow','Location','best');

title('Flow Response');
grid on;
hold off;

subplot(3,1,3);

plot(t,N_history,'LineWidth',1.5);

xlabel('Time (s)');
ylabel('Pump Command (N)');
title('MPC Pump Control Action');
grid on;

%% 7. Performance Summary

fprintf('\n===== CLOSED-LOOP MPC PERFORMANCE =====\n');

fprintf('Final Pressure: %.4f kPa\n',P_history(end)/1000);

fprintf('Final Flow: %.4f L/s\n',Q_history(end)*1000);

fprintf('Final Pump Command: %.4f\n',N_history(end));

fprintf('Maximum Pressure: %.4f kPa\n',max(P_history)/1000);

fprintf('Minimum Pressure: %.4f kPa\n',min(P_history)/1000);

fprintf('Maximum Pressure Deviation: %.4f kPa\n', ...
    max(abs(P_history/1000-166)));

fprintf('Minimum Pump Command: %.4f\n',min(N_history));

fprintf('Maximum Pump Command: %.4f\n',max(N_history));