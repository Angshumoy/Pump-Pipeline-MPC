%% Pump and Pipeline Parameters

% Fluid and pipeline
rho = 1000;          % Water density (kg/m^3)
L   = 50;            % Pipeline length (m)
Dp  = 0.05;          % Internal pipe diameter (m)
Ap  = pi*Dp^2/4;     % Pipe cross-sectional area (m^2)

% Hydraulic inertance
Ih = rho*L/Ap;

% Hydraulic compliance (illustrative)
Ch = 1e-7;            % m^3/Pa

% Pump characteristic coefficients
a = 4e5;              % Pa
b = 2e10;             % Pa/(m^3/s)^2

% Hydraulic resistance
Rh = 1e10;            % Pa/(m^3/s)^2

% Reference pressure (gauge)
Pr = 0;               % Pa

% Initial operating point
Q0  = 1e-3;           % 1 L/s
P0  = 166e3;          % 166 kPa
N0  = 0.7;            % 70% rated speed
Qd0 = 1e-3;           % 1 L/s

% Simulation
t_stop = 30;          % seconds

disp(['Hydraulic inertance = ', num2str(Ih)])


pump_pressure = a*N0^2 - b*Q0^2;

pressure_losses = (P0-Pr) + Rh*Q0^2;

disp(pump_pressure)
disp(pressure_losses)
disp(pump_pressure-pressure_losses)