% clc;
% fprintf('\n========== MPC PROJECT REQUIREMENTS CHECK ==========\n');
% 
% %% 1. MATLAB VERSION
% fprintf('\n--- 1. MATLAB ---\n');
% fprintf('Version: %s\n', version);
% fprintf('Release: %s\n', version('-release'));
% 
% %% 2. TOOLBOXES
% fprintf('\n--- 2. REQUIRED TOOLBOXES ---\n');
% 
% v = ver;
% installed = {v.Name};
% 
% required = {
%     'Control System Toolbox'
%     'System Identification Toolbox'
%     };
% 
% for i = 1:length(required)
%     if any(strcmpi(installed, required{i}))
%         fprintf('[INSTALLED] %s\n', required{i});
%     else
%         fprintf('[MISSING]   %s\n', required{i});
%     end
% end
% 
% %% 3. YALMIP
% fprintf('\n--- 3. YALMIP ---\n');
% 
% if ~isempty(which('sdpvar')) && ~isempty(which('optimize'))
%     fprintf('[DETECTED] YALMIP is accessible.\n');
%     fprintf('sdpvar: %s\n', which('sdpvar'));
%     fprintf('optimize: %s\n', which('optimize'));
% else
%     fprintf('[MISSING] YALMIP is not accessible.\n');
% end
% 
% %% 4. MOSEK
% fprintf('\n--- 4. MOSEK ---\n');
% 
% if ~isempty(which('mosekopt'))
%     fprintf('[DETECTED] MOSEK interface is accessible.\n');
%     fprintf('Interface: %s\n', which('mosekopt'));
% else
%     fprintf('[MISSING] MOSEK interface not found.\n');
% end
% 
% %% 5. MPT3 (OPTIONAL ALTERNATIVE)
% fprintf('\n--- 5. MPT3 ---\n');
% 
% if ~isempty(which('mpt_init'))
%     fprintf('[DETECTED] MPT3 is accessible.\n');
% else
%     fprintf('[NOT DETECTED] MPT3 is not on MATLAB path.\n');
% end
% 
% %% 6. CONTROL FUNCTION CHECK
% fprintf('\n--- 6. CONTROL FUNCTIONS ---\n');
% 
% functions = {'tf','ss','lsim','step','feedback','iddata','tfest'};
% 
% for i = 1:length(functions)
%     if ~isempty(which(functions{i}))
%         fprintf('[AVAILABLE] %s\n', functions{i});
%     else
%         fprintf('[NOT FOUND] %s\n', functions{i});
%     end
% end
% 
% fprintf('\n========== INITIAL CHECK COMPLETE ==========\n');

clc;

yalmip('clear');

x = sdpvar(1,1);

Constraints = [x >= 1];

Objective = x;

options = sdpsettings('solver','mosek','verbose',1);

diagnostics = optimize(Constraints,Objective,options);

if diagnostics.problem == 0
    fprintf('\nSUCCESS: YALMIP + MOSEK working!\n');
    value(x)
else
    fprintf('\nOPTIMIZATION FAILED:\n');
    disp(diagnostics.info);
end