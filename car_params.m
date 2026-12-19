% CAR AND CONTROLLER PARAMETERS
% Used by cruise_control.m AND by the Simulink model.
% Change a value here and it changes everywhere.

m     = 1000;   % car mass (kg)
b     = 50;     % friction + air drag coefficient (N.s/m)
Ts    = 0.1;    % sampling period (s)
v_ref = 20;     % desired speed (m/s)  -> 20 m/s = 72 km/h

Kp = 300;       % proportional gain
Ki = 15;        % integral gain
Kd = 5;         % derivative gain

hill_angle = 3;                     % road slope (degrees)
F_hill = m*9.81*sind(hill_angle);   % force pulling the car back on the hill (N)
t_hill = 60;                        % time when the car reaches the hill (s)
