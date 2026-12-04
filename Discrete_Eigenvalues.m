format long g

disp('Ad =');
disp(Ad);

disp('Bd =');
disp(Bd);

disp('Dd =');
disp(Dd);

disp('Discrete Eigenvalues:');
disp(eig(Ad));

Co = ctrb(Ad,Bd(:,1));
Ob = obsv(Ad,Cd);

fprintf('Controllability Rank: %d\n',rank(Co));
fprintf('Observability Rank: %d\n',rank(Ob));