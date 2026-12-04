%% 7. Scaling for MPC

% State scaling
Sx = diag([1e-3, 1e3]);

% Input and disturbance scaling
Su = 0.1;
Sd = 1e-3;

% Scaled state-space matrices
A_m = Sx \ (Ad*Sx);

B_m = Sx \ (Bd(:,1)*Su);

E_m = Sx \ (Bd(:,2)*Sd);

C_m = eye(2);

%% 8. Verify Scaled Model

disp('Scaled A matrix:');
disp(A_m);

disp('Scaled B matrix:');
disp(B_m);

disp('Scaled E matrix:');
disp(E_m);

disp('Scaled system eigenvalues:');
disp(eig(A_m));

disp('Scaled controllability rank:');
disp(rank(ctrb(A_m,B_m)));

