%% BUILD THE SIMULINK MODEL (run this once)
% Creates cruise_control_sim.slx, runs it, and opens the two scopes.
% Every block runs with sample time Ts -> a DISCRETE-TIME closed loop.
%
%   desired speed --> (+) --> Discrete PID --> (+) --> Car G(z) --+--> speed
%                      ^ -                      ^ -               |
%                      |                   hill force             |
%                      +------------- feedback -------------------+

car_params;
mdl = 'cruise_control_sim';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);  open_system(mdl);

% ---- blocks ----
add_block('simulink/Sources/Step', [mdl '/Desired speed'], ...
    'Time', '0', 'After', 'v_ref', 'SampleTime', 'Ts', 'Position', [30 100 60 130]);
add_block('simulink/Math Operations/Sum', [mdl '/Error'], ...
    'Inputs', '+-', 'Position', [110 100 140 130]);
add_block('simulink/Discrete/Discrete PID Controller', [mdl '/Discrete PID'], ...
    'P', 'Kp', 'I', 'Ki', 'D', 'Kd', 'SampleTime', 'Ts', ...
    'IntegratorMethod', 'Backward Euler', 'FilterMethod', 'Backward Euler', ...
    'Position', [190 95 270 135]);
try    % ideal derivative Kd/Ts*(1 - z^-1), same as Lecture 6
    set_param([mdl '/Discrete PID'], 'UseFilter', 'off');
catch  % older MATLAB versions: a very fast filter gives the same result
    set_param([mdl '/Discrete PID'], 'N', '1e6');
end
add_block('simulink/Sources/Step', [mdl '/Hill force'], ...
    'Time', 't_hill', 'After', 'F_hill', 'SampleTime', 'Ts', 'Position', [300 190 330 220]);
add_block('simulink/Math Operations/Sum', [mdl '/Forces'], ...
    'Inputs', '+-', 'Position', [330 100 360 130]);
add_block('simulink/Discrete/Discrete Transfer Fcn', [mdl '/Car G(z)'], ...
    'Numerator', '(1-exp(-b*Ts/m))/b', 'Denominator', '[1 -exp(-b*Ts/m)]', ...
    'SampleTime', 'Ts', 'Position', [410 95 530 135]);
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], ...
    'Inputs', '2', 'Position', [600 85 605 145]);
add_block('simulink/Sinks/Scope', [mdl '/Speed scope'], 'Position', [650 100 680 130]);
add_block('simulink/Sinks/Scope', [mdl '/Engine force scope'], 'Position', [330 20 360 50]);

% ---- wires ----
add_line(mdl, 'Desired speed/1', 'Error/1');
add_line(mdl, 'Error/1', 'Discrete PID/1');
add_line(mdl, 'Discrete PID/1', 'Forces/1');
add_line(mdl, 'Hill force/1', 'Forces/2');
add_line(mdl, 'Forces/1', 'Car G(z)/1');
add_line(mdl, 'Car G(z)/1', 'Error/2', 'autorouting', 'on');     % feedback
add_line(mdl, 'Desired speed/1', 'Mux/1', 'autorouting', 'on');
add_line(mdl, 'Car G(z)/1', 'Mux/2');
add_line(mdl, 'Mux/1', 'Speed scope/1');
add_line(mdl, 'Discrete PID/1', 'Engine force scope/1', 'autorouting', 'on');

% ---- simulation settings: fixed-step discrete solver ----
set_param(mdl, 'InitFcn', 'car_params', 'StopTime', '120', ...
    'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'Ts');

save_system(mdl);
sim(mdl);
open_system([mdl '/Speed scope']);
open_system([mdl '/Engine force scope']);
