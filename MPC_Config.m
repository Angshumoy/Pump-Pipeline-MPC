clc;
close all;

%% 1. MPC Configuration

Ts = 0.05;

Np = 200;
Nc = 20;

N0 = 0.7;

N_min = 0.3;
N_max = 1.0;

dN_max = 0.05;

rho = 0.1;

%% 2. Verify Model Availability

assert(exist('A_m','var') == 1, 'A_m not found');
assert(exist('B_m','var') == 1, 'B_m not found');
assert(exist('E_m','var') == 1, 'E_m not found');

% 2.1 Model Dimension Check
assert(isequal(size(A_m),[2 2]), 'Invalid A_m dimensions');
assert(isequal(size(B_m),[2 1]), 'Invalid B_m dimensions');
assert(isequal(size(E_m),[2 1]), 'Invalid E_m dimensions');

%% 3. Prediction Matrices

nx = 2;

Sx = zeros(nx*Np,nx);
Su = zeros(nx*Np,Nc);

F = eye(nx);
G = zeros(nx,Nc);

for k = 1:Np

    F = A_m*F;

    T = zeros(1,Nc);
    T(1:min(k,Nc)) = 1;

    G = A_m*G + B_m*T;

    rows = (k-1)*nx+1:k*nx;

    Sx(rows,:) = F;
    Su(rows,:) = G;

end

%% 4. Cost Function

% Penalize pressure deviation, not flow deviation

Q = diag([0 1]);

Qbar = kron(eye(Np),Q);

Rbar = rho*eye(Nc);

H = 2*(Su'*Qbar*Su + Rbar);

H = (H+H')/2 + 1e-9*eye(Nc);

%% 5. Input Constraints

% v = (N-N0)/0.1

v_min = (N_min-N0)/0.1;
v_max = (N_max-N0)/0.1;

dv_max = dN_max/0.1;

L = tril(ones(Nc));

Aineq = [L; -L];

%% 6. Simulation Configuration

Tend = 40;

t = 0:Ts:Tend;

n = length(t);

z = zeros(2,1);

v = 0;

N_history = zeros(n,1);

P_history = zeros(n,1);
Q_history = zeros(n,1);

N_history(1) = N0;
P_history(1) = 166;
Q_history(1) = 1;

dU_history = zeros(n,1);

options = optimoptions('quadprog', ...
    'Display','off');

%% 7. Closed-Loop MPC Simulation

for k = 1:n-1

    % Demand disturbance
    if t(k) < 10
        w = 0;
    else
        w = 0.2;
    end

    % Predicted free response
    f = zeros(nx*Np,1);

    state = z;

    for j = 1:Np

        state = A_m*state + B_m*v + E_m*w;

        rows = (j-1)*nx+1:j*nx;

        f(rows) = state;

    end

    % Quadratic objective
    q = 2*Su'*Qbar*f;

    % Constraints on absolute pump command
    bineq = [
        (v_max-v)*ones(Nc,1);
        -(v_min-v)*ones(Nc,1)
    ];

    % Constraints on control increments
    lb = -dv_max*ones(Nc,1);
    ub =  dv_max*ones(Nc,1);

    % Solve QP
    [du,~,exitflag] = quadprog( ...
        H,q,Aineq,bineq,[],[],lb,ub,[],options);

    if exitflag <= 0
        error('MPC optimization failed at t = %.2f s',t(k));
    end

    % Apply first optimal control move
    v = v + du(1);

    % Update plant state
    z = A_m*z + B_m*v + E_m*w;

    % Store results
    N_history(k+1) = N0 + 0.1*v;

    Q_history(k+1) = 1 + z(1);

    P_history(k+1) = 166 + z(2);

    dU_history(k+1) = 0.1*du(1);

end

%% 8. Plot Results

figure;

plot(t,P_history,'LineWidth',1.5);
hold on;
yline(166,'--');
xline(10,':r');

xlabel('Time (s)');
ylabel('Pressure (kPa)');
title('MPC Pressure Control');

grid on;

figure;

plot(t,Q_history,'LineWidth',1.5);
xline(10,':r');

xlabel('Time (s)');
ylabel('Flow (L/s)');
title('MPC Flow Response');

grid on;

figure;

plot(t,N_history,'LineWidth',1.5);
yline(N_min,'--');
yline(N_max,'--');
xline(10,':r');

xlabel('Time (s)');
ylabel('Normalized Pump Command');
title('MPC Pump Speed Control');

grid on;

%% 9. Final Results

fprintf('\nMPC Simulation Results\n');

fprintf('Final Pressure: %.3f kPa\n',P_history(end));

fprintf('Final Flow: %.3f L/s\n',Q_history(end));

fprintf('Final Pump Command: %.4f\n',N_history(end));



%% MPC Performance Analysis

idx = t >= 10;

pressure_error = P_history(idx) - 166;

fprintf('\n===== MPC PERFORMANCE =====\n');

fprintf('Maximum Pressure: %.4f kPa\n', ...
    max(P_history(idx)));

fprintf('Minimum Pressure: %.4f kPa\n', ...
    min(P_history(idx)));

fprintf('Maximum Pressure Deviation: %.4f kPa\n', ...
    max(abs(pressure_error)));

fprintf('Final Pressure: %.4f kPa\n', ...
    P_history(end));

fprintf('Final Flow: %.4f L/s\n', ...
    Q_history(end));

fprintf('Final Pump Command: %.4f\n', ...
    N_history(end));

fprintf('Minimum Pump Command: %.4f\n', ...
    min(N_history(idx)));

fprintf('Maximum Pump Command: %.4f\n', ...
    max(N_history(idx)));