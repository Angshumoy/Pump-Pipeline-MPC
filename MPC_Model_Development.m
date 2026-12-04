clc;
close all;

%% 1. Load Existing Plant Parameters

run('Pump_Sanity_Check.m');

%% 2. Linearized State-Space Matrices

A = [-2*(b+Rh)*Q0/Ih, -1/Ih;
    1/Ch,             0];

B = [2*a*N0/Ih;
    0];

E = [0;
    -1/Ch];

C = eye(2);

D = zeros(2,2);

%% 3. Continuous-Time State-Space Model

sys_c = ss(A,[B E],C,D);

disp('Continuous-Time State-Space Model:');

sys_c

%% 4. Eigenvalue Analysis

disp('System Eigenvalues:');

eig(A)

%% 5. Discretization

Ts = 0.05;

sys_d = c2d(sys_c,Ts,'zoh');

[Ad,Bd,Cd,Dd] = ssdata(sys_d);

disp('Discrete-Time Matrices:');

disp('Ad = ');
disp(Ad);

disp('Bd = ');
disp(Bd);

disp('Cd = ');
disp(Cd);

disp('Dd = ');
disp(Dd);