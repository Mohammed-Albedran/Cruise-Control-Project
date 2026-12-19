# Project Explanation: Digital Cruise Control with a Discrete PID

## The idea in one paragraph

A car should keep a fixed speed (20 m/s = 72 km/h) by itself. Every **0.1 s** a computer
(the digital controller) does four things: it **reads** the speed, **compares** it with
the desired speed (the difference is the *error*), **calculates** a new engine force
with a PID formula, and **applies** that force. The force is held constant until the
next sample (Zero-Order Hold). Because the controller only works at sampling instants,
the whole system is a **discrete-time closed-loop system**.

```
desired speed --> (+) --> Discrete PID --> (+) --> Car G(z) --+--> speed
                   ^ -       D(z)           ^ -               |
                   |                   hill force             |
                   +------------- feedback (sensor) ----------+
```

## The 3 files and how they work together

| File | Job | Do you run it? |
|---|---|---|
| `car_params.m` | Stores all the numbers (mass, gains, Ts, ...) | No. The other two files load it automatically |
| `cruise_control.m` | Does the math and draws 3 figures | **Yes, run it first** |
| `build_simulink_model.m` | Builds and runs the Simulink model | **Yes, run it second** |

Both runnable files start by calling `car_params`, so all numbers come from one place.

---

## File 1: `car_params.m`: the numbers

```matlab
m     = 1000;   % car mass (kg)
```
The car's mass: a normal small car weighs about 1000 kg.

```matlab
b     = 50;     % friction + air drag coefficient (N.s/m)
```
The force that slows the car down: road friction plus air drag. We model it as `b × speed`,
so at 20 m/s the drag is 50 × 20 = 1000 N.

```matlab
Ts    = 0.1;    % sampling period (s)
```
**Sampling period**: the controller reads the speed and updates the force every 0.1 s
(10 times per second, so fs = 1/Ts = 10 Hz). This is the same Ts used in the lectures.

```matlab
v_ref = 20;     % desired speed (m/s)  -> 20 m/s = 72 km/h
```
The speed the driver sets on the cruise control (the *reference* r[k]).

```matlab
Kp = 300;       % proportional gain
Ki = 15;        % integral gain
Kd = 5;         % derivative gain
```
The three PID gains. We picked them so the car reaches 20 m/s smoothly:
**no overshoot**, rise time about 7 s, and an engine force that a real car can produce (about 7000 N at most).
- **Kp** reacts to the **present** error (bigger error means more force).
- **Ki** reacts to the **past** error (it accumulates). This term removes the steady-state error.
- **Kd** reacts to the **change** in error (how fast the error is changing).

```matlab
hill_angle = 3;                     % road slope (degrees)
F_hill = m*9.81*sind(hill_angle);   % force pulling the car back on the hill (N)
t_hill = 60;                        % time when the car reaches the hill (s)
```
These are used only in Simulink. At t = 60 s the car starts climbing a 3° hill. Gravity
pulls it back with `m·g·sin(θ)` = 1000 × 9.81 × sin(3°) ≈ **513 N**. This is a
**disturbance**, and the controller must reject it. (`sind` is sine with the angle in degrees.)

---

## File 2: `cruise_control.m`: the analysis

```matlab
clear; clc; close all;
```
Deletes old variables, clears the Command Window, and closes old figures, so we start clean.

```matlab
car_params;
```
Runs `car_params.m`, which loads m, b, Ts, v_ref, Kp, Ki, Kd into the workspace.

### Section 1: car model, from G(s) to G(z) (Lecture 4, Lab 4)

```matlab
G_s = tf(1, [m b]);
```
Newton's 2nd law for the car: `m·dv/dt = u − b·v`
(mass × acceleration = engine force − drag).
Taking the Laplace transform gives `G(s) = V(s)/U(s) = 1/(m·s + b)`.
`tf(num, den)` creates this transfer function: the numerator is `1`, the denominator is `[m b]` = `1000s + 50`.

```matlab
G_z = c2d(G_s, Ts, 'zoh')
```
**Converts the car model from continuous (s) to discrete (z)** using the
**Zero-Order Hold** method (`'zoh'`). This is the exact method from Lecture 4 (the DC motor example).
There is no semicolon, so MATLAB prints the result:
`G(z) = 9.975e-05 / (z − 0.995)`.

```matlab
a = exp(-b*Ts/m);
```
The hand calculation of the plant pole: `a = e^(−b·Ts/m) = e^(−0.005) = 0.99501`.
It matches the pole that `c2d` gave, which proves the hand result.

```matlab
fprintf('Plant pole = %.5f  -> inside the unit circle, ...', a);
fprintf('Car difference equation: v[k+1] = %.5f v[k] + %.4e u[k]\n\n', a, (1-a)/b);
```
Prints the pole and the car's **difference equation**:
`v[k+1] = 0.99501·v[k] + 9.975e-5·u[k]`.
This means the next speed = (almost all of the current speed) + (a small effect of the force).
`|0.995| < 1`, so the car alone is stable (Lecture 5).

### Section 2: digital PID controller (Lecture 6, Lecture 8)

```matlab
z   = tf('z', Ts);
```
Creates the variable `z` so we can write transfer functions in z directly (Lab 5 does the same).

```matlab
D_z = Kp + Ki*Ts/(1 - z^(-1)) + Kd/Ts*(1 - z^(-1));
```
**The digital PID transfer function, written exactly like Lecture 6:**
- `Kp`: the proportional part
- `Ki*Ts/(1 − z⁻¹)`: the integral, approximated by **Backward Euler** (a running sum of the error)
- `Kd/Ts*(1 − z⁻¹)`: the derivative, approximated by a **backward difference** (e[k] − e[k−1]) / Ts

```matlab
b0 = Kp + Ki*Ts + Kd/Ts;
b1 = -Kp - 2*Kd/Ts;
b2 = Kd/Ts;
```
The coefficients from Lecture 6 that turn D(z) into a difference equation:
b0 = 351.5, b1 = −400, b2 = 50.

```matlab
fprintf('PID difference equation: u[k] = u[k-1] + ...', b0, b1, b2);
```
Prints the equation the computer actually runs every 0.1 s:
**`u[k] = u[k−1] + 351.5·e[k] − 400·e[k−1] + 50·e[k−2]`**.
The new force = the old force + a correction based on the last three errors.

### Section 3: closed loop (Lecture 6, Lab 5)

```matlab
T_z = feedback(D_z*G_z, 1);
```
Builds the closed loop with unity negative feedback:
`T(z) = D(z)G(z) / (1 + D(z)G(z))`. The `1` means the sensor measures speed exactly.

```matlab
disp('Closed-loop poles:');  disp(pole(T_z));
disp('Pole magnitudes |z|:'); disp(abs(pole(T_z)));
```
Prints the closed-loop poles (≈ 0.9950, 0.9701, 0.0052) and their magnitudes.

```matlab
fprintf('Stable (all |z| < 1)? %d\n\n', isstable(T_z));
```
`isstable` checks whether every pole is inside the unit circle. It prints **1** (yes, stable).

```matlab
info = stepinfo(T_z);
```
Measures the step response: rise time, settling time, overshoot (Lab 5).

```matlab
ess  = abs(1 - dcgain(T_z));
```
Steady-state error. `dcgain` gives the final value for a unit step, which is T(1).
The error = 1 − final value, and it equals **0** because the integral term removes it.

```matlab
fprintf('Rise time          = %.2f s\n', info.RiseTime);       % 7.20 s
fprintf('Settling time      = %.2f s\n', info.SettlingTime);   % 13.00 s
fprintf('Overshoot          = %.2f %%\n', info.Overshoot);     % 0 %
fprintf('Steady-state error = %.4f\n', ess);                  % 0
```
Prints the four performance results.

### Section 4: Figure 1, open loop vs closed loop (Lab 5)

```matlab
figure;
step(b*v_ref*G_z, v_ref*T_z, 0:Ts:100); grid on;
```
Draws two responses on the same plot, from 0 to 100 s:
- **Open loop** `b*v_ref*G_z`: no controller, just a fixed pedal force of 1000 N
  (exactly the force needed for 20 m/s). It is very slow (about 80 s) and can't correct anything.
- **Closed loop** `v_ref*T_z`: with the PID, it reaches 20 m/s in about 13 s.

Multiplying by `v_ref` makes the step 20 m/s instead of 1. The plot looks like stairs
because the system is discrete.

```matlab
legend(...); title(...); ylabel('Speed (m/s)');
```
Adds labels to the figure.

### Section 5: Figure 2, P vs PI vs PID (Lecture 6)

```matlab
T_P  = feedback(Kp*G_z, 1);
T_PI = feedback((Kp + Ki*Ts/(1 - z^(-1)))*G_z, 1);
```
Builds the closed loop again with only P, and with only PI (the same as Lecture 6's comparison).

```matlab
step(v_ref*T_P, v_ref*T_PI, v_ref*T_z, 0:Ts:40);
```
Draws all three together:
- **P** stops at **17.1 m/s** (it always leaves an error).
- **PI** and **PID** reach **20 m/s** exactly (the integral removes the error).
- PI and PID look almost the same, because the car is a first-order system, so the D term
  has very little effect (Lecture 6: "PID is not necessarily faster than PI").

### Section 6: Figure 3, pole-zero map (Lecture 5)

```matlab
pzmap(T_z); grid on;
```
Draws the closed-loop poles (**x**) and zeros (**o**) with the unit circle.
All poles are inside the circle, so the system is **stable**.

---

## File 3: `build_simulink_model.m`: the Simulink part

This file **draws the Simulink model automatically** using code, so you don't have to drag
blocks by hand. After it runs once, the file `cruise_control_sim.slx` exists and you can open it like any model.

```matlab
car_params;
mdl = 'cruise_control_sim';
```
Loads the numbers and sets the model's name.

```matlab
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);  open_system(mdl);
```
If the model is already open, close it without saving. Then create a new empty model and open it.

### The blocks (`add_block` = put a block in the model)

| Code block name | Simulink block | What it represents |
|---|---|---|
| `Desired speed` | Step (value `v_ref`, from t = 0) | The driver sets the cruise control to 20 m/s: r[k] |
| `Error` | Sum `+-` | e[k] = desired speed − measured speed |
| `Discrete PID` | Discrete PID Controller (P=Kp, I=Ki, D=Kd) | The digital controller D(z) |
| `Hill force` | Step (value `F_hill`, at t = 60 s) | The hill disturbance, 513 N |
| `Forces` | Sum `+-` | Total force = engine force − hill force |
| `Car G(z)` | Discrete Transfer Fcn | The car model G(z) = (1/b)(1−a)/(z−a) |
| `Mux` | Mux (2 inputs) | Joins the desired and actual speed into one scope |
| `Speed scope` | Scope | Shows desired speed (yellow) and actual speed (blue) |
| `Engine force scope` | Scope | Shows the force the controller asks for |

Important settings inside `add_block`:
- `'SampleTime', 'Ts'`: every block runs every 0.1 s, so the model is **discrete**.
- `'IntegratorMethod', 'Backward Euler'` and `'FilterMethod', 'Backward Euler'`: make the
  Simulink PID use the **same formula as Lecture 6**. Simulink's default is Forward Euler, which is different.
- `'Numerator', '(1-exp(-b*Ts/m))/b'` and `'Denominator', '[1 -exp(-b*Ts/m)]'`: the hand-derived
  ZOH model of the car from Lecture 4, written directly into the block.
- `'Position', [...]`: only where the block sits on the screen.

```matlab
try
    set_param([mdl '/Discrete PID'], 'UseFilter', 'off');
catch
    set_param([mdl '/Discrete PID'], 'N', '1e6');
end
```
Turns off the derivative filter so the D term is the ideal `Kd/Ts·(1 − z⁻¹)` from the lecture.
If the lab has an old MATLAB without that option, it uses a very fast filter (N = 1,000,000) instead, which gives the same result.

### The wires (`add_line` = connect two blocks)

```matlab
add_line(mdl, 'Desired speed/1', 'Error/1');        % reference -> (+) input
add_line(mdl, 'Error/1', 'Discrete PID/1');         % error -> controller
add_line(mdl, 'Discrete PID/1', 'Forces/1');        % engine force -> (+)
add_line(mdl, 'Hill force/1', 'Forces/2');          % hill force -> (−)
add_line(mdl, 'Forces/1', 'Car G(z)/1');            % total force -> car
add_line(mdl, 'Car G(z)/1', 'Error/2', ...);        % FEEDBACK: speed -> (−) input
add_line(mdl, 'Desired speed/1', 'Mux/1', ...);     % desired speed -> scope
add_line(mdl, 'Car G(z)/1', 'Mux/2');               % actual speed -> scope
add_line(mdl, 'Mux/1', 'Speed scope/1');
add_line(mdl, 'Discrete PID/1', 'Engine force scope/1', ...);
```
`'Block/1'` means port number 1 of that block. The 6th line is the **feedback**, which is what
makes it a **closed loop**.

```matlab
set_param(mdl, 'InitFcn', 'car_params', 'StopTime', '120', ...
    'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'Ts');
```
Model settings:
- `InitFcn = car_params`: every time you press **Run** in Simulink, it reloads the numbers first.
- `StopTime = 120`: simulate 120 seconds.
- `Fixed-step` with the `FixedStepDiscrete` solver and step `Ts`: a purely **discrete-time** simulation.

```matlab
save_system(mdl);
sim(mdl);
open_system([mdl '/Speed scope']);
open_system([mdl '/Engine force scope']);
```
Saves the model as `cruise_control_sim.slx`, runs the simulation, and opens the two scopes.

### What the scopes show
- **Speed scope**: the speed rises to 20 m/s. At t = 60 s the hill slows the car to about
  18.8 m/s, then the PID adds force and brings the speed back toward 20.
- **Engine force scope**: about 7000 N at the start (to accelerate), then 1000 N to hold 20 m/s
  (equal to the drag), then about 1513 N on the hill (1000 drag + 513 hill).

---

## Likely questions from the doctor

| Question | Answer |
|---|---|
| Why is it discrete? | The controller samples every Ts = 0.1 s. The plant is converted to G(z) with ZOH, the PID is D(z), and all Simulink blocks are discrete with a discrete solver. |
| How did you get G(z)? | `c2d` with ZOH, which equals the Lecture 4 formula `(1/b)(1−a)/(z−a)`, `a = e^(−bTs/m)`. |
| How do you know it's stable? | All closed-loop poles have \|z\| < 1 (`isstable` = 1, and the pzmap shows them inside the circle). |
| Why is there no steady-state error? | The integral term (Ki). With P only, the speed stops at 17.1 m/s. |
| Why does PID look the same as PI? | The car is first order, so the derivative barely changes the response. |
| What is the disturbance? | A 3° hill (513 N). The closed loop corrects it; an open loop can't. |
