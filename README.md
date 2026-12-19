# Digital Cruise Control with a Discrete PID Controller

**Course:** Digital Control Systems (DICS412)

A car should drive at a set speed (20 m/s = 72 km/h). Every **Ts = 0.1 s** a digital
controller reads the speed, compares it with the desired speed, and changes the
engine force. Everything runs in **discrete time** in a **closed loop**.

## Files

| File | What it does |
|---|---|
| `car_params.m` | All the numbers (car mass, gains, Ts, hill). Change them here only. |
| `cruise_control.m` | The math: G(z), the PID D(z), the closed loop T(z), poles, stability, rise time, and 3 figures. |
| `build_simulink_model.m` | Builds the Simulink model `cruise_control_sim.slx`, runs it, and opens the scopes. |

## How to run

1. Open MATLAB and set this folder as the **Current Folder**.
2. Run `cruise_control.m`. It prints results in the Command Window and opens 3 figures.
3. Run `build_simulink_model.m` **once**. It creates `cruise_control_sim.slx` and runs it.
   After that, open `cruise_control_sim.slx` directly and press **Run**.

You need **MATLAB + Simulink + Control System Toolbox**, the same as the labs.

**On a lab PC (from a flash drive):** copy only the `.m` files. Don't bring the `.slx` file:
an `.slx` saved in a newer MATLAB (like MATLAB Online) won't open in an older lab MATLAB.
`build_simulink_model.m` builds a fresh one on the lab PC in a few seconds.

## The Simulink model

```
desired speed --> (+) --> Discrete PID --> (+) --> Car G(z) --+--> speed
                   ^ -                      ^ -               |
                   |                   hill force             |
                   +------------- feedback -------------------+
```

- Every block is discrete with sample time `Ts`, and the solver is fixed-step discrete.
- At **t = 60 s** the car reaches a **3° hill**, which pulls it back with 513 N.
  The PID notices the speed drop and adds engine force.
- The Discrete PID block is set to **Backward Euler** so it matches the lecture's D(z).
  Simulink's default is Forward Euler.

## The math (step by step)

**1. Car model** (Newton's law): `m·dv/dt = u − b·v` → `G(s) = 1 / (m·s + b)`

**2. Discrete model with ZOH** (Lecture 4): `G(z) = (1/b)·(1 − a) / (z − a)`, with `a = e^(−b·Ts/m) = 0.99501`

  → difference equation: `v[k+1] = 0.99501·v[k] + 9.975e-5·u[k]`

**3. Digital PID** (Lecture 6): `D(z) = Kp + Ki·Ts/(1 − z⁻¹) + Kd/Ts·(1 − z⁻¹)`

  → difference equation: `u[k] = u[k−1] + b0·e[k] + b1·e[k−1] + b2·e[k−2]`
  with `b0 = 351.5`, `b1 = −400`, `b2 = 50`

**4. Closed loop** (Lecture 6): `T(z) = D(z)G(z) / (1 + D(z)G(z))`. It is stable if all poles satisfy `|z| < 1` (Lecture 5).

## Expected results (Kp = 300, Ki = 15, Kd = 5)

| Result | Value |
|---|---|
| Closed-loop poles | ≈ 0.9950, 0.9701, 0.0052 → all inside the unit circle → **stable** |
| Rise time | ≈ 7.2 s |
| Settling time (2%) | ≈ 13 s |
| Overshoot | 0 % |
| Steady-state error | 0 (the integral term removes it) |
| Open loop (fixed force, no controller) | takes ≈ 78 s to settle, and can't correct for a hill |
| P only | stops at ≈ 17.1 m/s instead of 20, so it always leaves an error |
| Hill in Simulink | speed drops to ≈ 18.8 m/s, then the PID brings it back toward 20 |
| Engine force | starts at 7030 N, holds 1000 N at 20 m/s, about 1513 N on the hill |

**Notes for the discussion:**
- **PI and PID look almost the same.** The car model is first order, so the derivative
  term barely changes anything. Lecture 6 says the same: "PID is not necessarily faster
  than PI".
- One closed-loop pole (0.9950) sits almost on top of a controller zero, so the two
  nearly cancel. You can see it in the pole-zero map.

## Where each part comes from in the course

| Part of the project | Lecture / Lab |
|---|---|
| Sampling, Ts, ZOH, digital loop structure | Lecture 1, Lab 1 |
| Difference equations | Lecture 3, Lab 3 |
| `c2d(..., 'zoh')` exact discrete model | Lecture 4, Lab 4 (same steps as the DC motor example) |
| Poles and the unit circle, `pzmap` | Lecture 5, Lab 5 |
| Closed loop, P / PI / PID, `feedback`, `stepinfo` | Lecture 6, Lab 5 |
| Backward Euler for the PID | Lecture 8 |
