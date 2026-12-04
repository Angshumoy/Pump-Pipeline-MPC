function [N_cmd,info] = MPC_Step(Q_meas,P_meas,Qd_meas,N_prev,A_m,B_m,E_m)

%% 1. MPC Configuration

Ts = 0.05;

Np = 200;
Nc = 20;

N0 = 0.7;

N_min = 0.3;
N_max = 1.0;

dN_max = 0.05;

rho = 0.1;

%% 2. Persistent Prediction Matrices

persistent H Su Qbar Aineq lb ub options

if isempty(H)

    nx = 2;

    % Prediction matrix construction
    Su = zeros(nx*Np,Nc);

    F = eye(nx);
    G = zeros(nx,Nc);

    for k = 1:Np

        F = A_m*F;

        T = zeros(1,Nc);
        T(1:min(k,Nc)) = 1;

        G = A_m*G + B_m*T;

        rows = (k-1)*nx+1:k*nx;

        Su(rows,:) = G;

    end

    % Cost function
    Q = diag([0 1]);

    Qbar = kron(eye(Np),Q);

    Rbar = rho*eye(Nc);

    H = 2*(Su'*Qbar*Su + Rbar);

    H = (H+H')/2 + 1e-9*eye(Nc);

    % Pump command constraints
    v_min = (N_min-N0)/0.1;
    v_max = (N_max-N0)/0.1;

    dv_max = dN_max/0.1;

    L = tril(ones(Nc));

    Aineq = [L; -L];

    lb = -dv_max*ones(Nc,1);
    ub =  dv_max*ones(Nc,1);

    options = optimoptions('quadprog', ...
        'Display','off');

end

%% 3. Convert Measurements into Scaled Deviations

z = [
    (Q_meas - 0.001)/0.001;
    (P_meas - 166000)/1000
];

w = (Qd_meas - 0.001)/0.001;

v = (N_prev-N0)/0.1;

%% 4. Calculate Free Response

nx = 2;

f = zeros(nx*Np,1);

state = z;

for j = 1:Np

    state = A_m*state + B_m*v + E_m*w;

    rows = (j-1)*nx+1:j*nx;

    f(rows) = state;

end

%% 5. Formulate Optimization Problem

q = 2*Su'*Qbar*f;

v_min = (N_min-N0)/0.1;
v_max = (N_max-N0)/0.1;

bineq = [
    (v_max-v)*ones(Nc,1);
    -(v_min-v)*ones(Nc,1)
];

%% 6. Solve Quadratic Programming Problem

[du,~,exitflag] = quadprog( ...
    H,q,Aineq,bineq,[],[],lb,ub,[],options);

if exitflag <= 0

    error('MPC optimization failed. Exit flag: %d',exitflag);

end

%% 7. Calculate New Pump Command

v_new = v + du(1);

N_cmd = N0 + 0.1*v_new;

%% 8. Return Controller Information

info.exitflag = exitflag;

info.pressure_deviation = z(2);

info.flow_deviation = z(1);

info.control_increment = 0.1*du(1);

info.predicted_control = N_cmd;

end