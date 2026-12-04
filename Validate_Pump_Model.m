clc;
clear;
close all;

%% 1. System Parameters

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

%% 2. Operating Conditions

N0  = 0.7;
Q0  = 1e-3;
P0  = 166e3;

Qd0 = 1e-3;
Qd1 = 1.2e-3;

t_step = 10;
t_end  = 100;

x0 = [Q0; P0];

%% 3. Initial Equilibrium Check

pump_pressure = a*N0^2 - b*Q0^2;

required_pressure = (P0-Pr) + Rh*Q0^2;

fprintf('Initial Equilibrium Check\n');
fprintf('Pump pressure: %.3f Pa\n', pump_pressure);
fprintf('Required pressure: %.3f Pa\n', required_pressure);
fprintf('Residual: %.6e Pa\n\n', ...
        pump_pressure-required_pressure);

%% 4. ODE45 Simulation: Before Demand Change

[t1,x1] = ode45(@(t,x) hydraulic_model( ...
    t,x,N0,Qd0,a,b,Rh,Pr,Ih,Ch), ...
    [0 t_step],x0);

%% 5. ODE45 Simulation: After Demand Change

x_step = x1(end,:)';

[t2,x2] = ode45(@(t,x) hydraulic_model( ...
    t,x,N0,Qd1,a,b,Rh,Pr,Ih,Ch), ...
    [t_step t_end],x_step);

%% 6. Combine Results

t = [t1; t2(2:end)];
x = [x1; x2(2:end,:)];

Q = x(:,1);
P = x(:,2);

%% 7. Theoretical Final Equilibrium

Q_final = Qd1;

P_final = Pr + a*N0^2 ...
          - (b+Rh)*Q_final^2;

fprintf('Expected Final Equilibrium\n');
fprintf('Flow: %.6f m^3/s\n',Q_final);
fprintf('Pressure: %.3f kPa\n\n',P_final/1000);

fprintf('ODE45 Final Values\n');
fprintf('Flow: %.6f m^3/s\n',Q(end));
fprintf('Pressure: %.3f kPa\n',P(end)/1000);

%% 8. Plot Flow

figure;

plot(t,Q*1000,'LineWidth',1.5);
xline(t_step,'--r','Demand Step');

xlabel('Time (s)');
ylabel('Flow (L/s)');
title('Open-Loop Flow Response');

grid on;

%% 9. Plot Pressure

figure;

plot(t,P/1000,'LineWidth',1.5);
xline(t_step,'--r','Demand Step');

xlabel('Time (s)');
ylabel('Pressure (kPa)');
title('Open-Loop Pressure Response');

grid on;


%% Hydraulic Model

function dx = hydraulic_model(~,x,N,Qd,a,b,Rh,Pr,Ih,Ch)

    Q = x(1);
    P = x(2);

    DeltaP_pump = a*N^2 - b*Q^2;

    DeltaP_friction = Rh*Q*abs(Q);

    dQ = (DeltaP_pump - (P-Pr) ...
          - DeltaP_friction)/Ih;

    dP = (Q-Qd)/Ch;

    dx = [dQ; dP];

end