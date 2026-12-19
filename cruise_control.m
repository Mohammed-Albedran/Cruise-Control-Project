%% DIGITAL CRUISE CONTROL WITH A DISCRETE PID CONTROLLER
% Digital Control Systems (DICS412) - course project
%
% Idea: every Ts seconds the controller reads the car speed, compares it
% with the desired speed, and changes the engine force to fix the error.
%
% Run this file first. Then run build_simulink_model.m for the Simulink part.

clear; clc; close all;
car_params;              % loads m, b, Ts, v_ref, Kp, Ki, Kd, ...

%% 1) Car model: G(s) -> G(z) using zero-order hold     (Lecture 4, Lab 4)
% Newton's law:  m*dv/dt = u - b*v   ->   G(s) = V(s)/U(s) = 1/(m*s + b)
G_s = tf(1, [m b]);
G_z = c2d(G_s, Ts, 'zoh')

a = exp(-b*Ts/m);        % plant pole (same hand result as the motor in Lecture 4)
fprintf('Plant pole = %.5f  -> inside the unit circle, the car alone is stable\n', a);
fprintf('Car difference equation: v[k+1] = %.5f v[k] + %.4e u[k]\n\n', a, (1-a)/b);

%% 2) Digital PID controller (backward Euler)            (Lecture 6, Lecture 8)
z   = tf('z', Ts);
D_z = Kp + Ki*Ts/(1 - z^(-1)) + Kd/Ts*(1 - z^(-1));

b0 = Kp + Ki*Ts + Kd/Ts;
b1 = -Kp - 2*Kd/Ts;
b2 = Kd/Ts;
fprintf('PID difference equation: u[k] = u[k-1] + %.1f e[k] %+.1f e[k-1] %+.1f e[k-2]\n\n', b0, b1, b2);

%% 3) Closed loop: T(z) = D(z)G(z) / (1 + D(z)G(z))       (Lecture 6, Lab 5)
T_z = feedback(D_z*G_z, 1);

disp('Closed-loop poles:');  disp(pole(T_z));
disp('Pole magnitudes |z|:'); disp(abs(pole(T_z)));
fprintf('Stable (all |z| < 1)? %d\n\n', isstable(T_z));

info = stepinfo(T_z);
ess  = abs(1 - dcgain(T_z));
fprintf('Rise time          = %.2f s\n', info.RiseTime);
fprintf('Settling time      = %.2f s\n', info.SettlingTime);
fprintf('Overshoot          = %.2f %%\n', info.Overshoot);
fprintf('Steady-state error = %.4f\n', ess);

%% 4) Figure 1: open loop vs closed loop                    (Lab 5)
% Open loop = hold the pedal at a fixed force (the force that should give 20 m/s)
figure;
step(b*v_ref*G_z, v_ref*T_z, 0:Ts:100); grid on;
legend('Open loop (fixed force)', 'Closed loop (PID)', 'Location', 'southeast');
title('Car speed: open loop vs closed loop'); ylabel('Speed (m/s)');

%% 5) Figure 2: compare P, PI and PID                       (Lecture 6)
T_P  = feedback(Kp*G_z, 1);
T_PI = feedback((Kp + Ki*Ts/(1 - z^(-1)))*G_z, 1);
figure;
step(v_ref*T_P, v_ref*T_PI, v_ref*T_z, 0:Ts:40); grid on;
legend('P', 'PI', 'PID', 'Location', 'southeast');
title('P vs PI vs PID'); ylabel('Speed (m/s)');

%% 6) Figure 3: closed-loop poles in the z-plane            (Lecture 5)
figure;
pzmap(T_z); grid on;
title('Closed-loop poles (all inside the unit circle = stable)');
