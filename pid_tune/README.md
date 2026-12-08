# pid_tune: motor step response and speed PID test

Bare-metal firmware for motor identification and speed PID tests. It drives
both motors and logs both encoders. HAL drivers and timer setup (`tim.c`)
come from `../stm32`. The PID here is a **test harness only**: the real
controller belongs in `../stm32/Core/Src/pid.c`.

| Timer | Use |
|---|---|
| TIM3 | PWM 20 kHz. Forward = CH1 (AIN1) and CH4 (BIN1), fast decay |
| TIM2, TIM4 | Encoder 1 (motor A), encoder 2 (motor B) |
| TIM1 | Sampling interrupt: 5 ms (open loop), 10 ms = PID period (closed loop) |
| SysTick | HAL tick (no RTOS) |

## Modes (build options, set by `run.sh`)

| Run | Sequence after reset + 3 s wait (LED blinks) |
|---|---|
| `DUTY=<d> ./run.sh` | Step from rest 0 -> d % at t = 0, log 5 s |
| `BASE=<b> DUTY=<d> ./run.sh` | Kick 80 % for 0.3 s, hold b % for 2 s, log; step b -> d % at t = 0.5 s |
| `CL=1 ./run.sh` | Closed loop, fixed gains (design point). Kick, hold 9 rad/s for 2 s, log the profile |
| `CL=2 ./run.sh` | Closed loop, gains scheduled on max(setpoint, measured speed) |
| `DUTY=0 ./run.sh` | Dry run, motors stay off. **Run this last** |

Closed-loop setpoint profile [rad/s]: 9 (0-0.5 s), 13, 20 (from 1.5 s),
28 (from 2.5 s), 9 (from 3.5 s).
`CL=3` (report gains, 3900 counts/rev, Kp 0.4803, Ki 25.16, T = 1 ms):
3 (0-0.5 s), 5, 7 (from 1.5 s), 9 (from 2.5 s), 3 (from 3.5 s) rad/s.
Run of 2026-12-08: `results/closed_loop/report_gains_3900.csv`, exported to
the report with `export_report.py`.

Logs: `float g_log[N][3]` = time [ms], encoder 1, encoder 2 [cumulative counts].
Closed loop also has `float g_duty[N][2]`, the duty applied during each period.
Output: `data/<name>_<date>.csv` (gitignored); runs kept for the report are
copied to `results/`.

Encoder: 7 PPR x4 x 1:50 gearbox = 1400 counts per wheel turn, so
1 count/s = 0.00449 rad/s. At 10 ms the speed is quantised to 0.45 rad/s.

Steps from rest re-run on 2026-12-08 at 60 / 80 / 100 % duty:
`results/step_duty*_3900.csv`, exported to the report with
`./export_motor_step.py results/step_duty60_3900.csv results/step_duty80_3900.csv results/step_duty100_3900.csv ../../report/latex_port/data/motor_step.csv`
(100 %: w_ss 11.56 / 11.79 rad/s, tau_1 35.4 / 36.0 ms).

## Scripts

| Script | Use |
|---|---|
| `fit_motor.py results/step_duty*.csv` | First-order fit of steps from rest |
| `fit_running.py results/running/*.csv` | Small-signal fit of steps while running (rad/s/V) |
| `tune_pid.py [tc_ms]` | Pole placement for the report's PID loop, checked on every band |
| `sim_schedule.py [tc_ms]` | Nonlinear check: fixed vs gain-scheduled PID |
| `analyze_closed_loop.py results/closed_loop/*.csv` | Step metrics of closed-loop runs |

## Results (2026-12-03, wheels off the ground, battery not logged)

### Step from rest (`results/step_duty*.csv`)

| Duty | Speed motor 1 / 2 [counts/s] | tau motor 1 / 2 [ms] |
|---|---|---|
| 50 % | did not start | |
| 60 % | 2579 / 2512 | 212 / 226 |
| 80 % | 4579 / 4624 | 60 / 57 |
| 100 % | 7264 / 7375 | 36 / 35 |

### Step while running (`results/running/`)

| Step | tau motor 1 / 2 [ms] | K motor 1 / 2 [rad/s/V] |
|---|---|---|
| 40 -> 55 % | 301 / 301 | 5.54 / 5.16 |
| 50 -> 65 % | 218 / 205 | 4.49 / 4.27 |
| 50 -> 65 % (repeat) | 218 / 215 | 4.37 / 4.23 |
| 65 -> 80 % | 87 / 88 | 8.37 / 8.83 |
| 85 -> 100 % | 30 / 31 | 9.23 / 9.34 |
| 65 -> 50 % (down) | 334 / 343 | 4.26 / 4.16 |

- The slow tau at low duty is **real**, not static friction at start-up: the
  running 50 -> 65 % step gives the same tau as the step from rest at 60 %.
- tau falls from ~300 ms to ~30 ms as the duty rises, and K doubles, so the
  plant changes a lot over the working range.
- Down-steps are slower than up-steps. Likely cause: fast decay (xIN2 = 0),
  the motor coasts during the PWM off-time. Not yet tested in slow decay.
- The motor also follows a **large** duty jump much faster than the small-signal
  tau: in closed loop a 9 -> 13 rad/s step saturated the duty at 1.0 and the
  wheel reached ~17 rad/s in 30 ms, then coasted back. tau depends on the duty
  applied, not on the speed.

### Speed PID (pole placement, `tune_pid.py`, `sim_schedule.py`)

Loop as in the report: PID (Tustin I, backward D) -> z^-1 -> ZOH -> 6 V -> motor,
T = 10 ms, u = u(k-1) + b0 e(k) + b1 e(k-1) + b2 e(k-2), e in rad/s, u in duty.
The z^3 coefficient is fixed by the plant, so the 4 poles must sum to 1 + a.
Placed: double pole for tc = 50 ms, double fast pole for the rest.

Fixed gains designed at 50 -> 65 % are **unstable on the 85 -> 100 % band**
(and on 65 -> 80 % for tc < 80 ms). One fixed set is stable everywhere only for
tc >= ~200 ms, no faster than the open-loop motor. Gain-scheduled sets, all
tc = 50 ms:

| Band (select on max(setpoint, speed)) | b0 | b1 | b2 |
|---|---|---|---|
| < 14 rad/s (50 -> 65 % plant) | 0.21867 | -0.21325 | 0.01415 |
| 14 .. 22 rad/s (65 -> 80 %) | 0.03764 | -0.03510 | 0.00193 |
| >= 22 rad/s (85 -> 100 %) | 0.00537 | -0.00352 | 0.00007 |

Design point as Kp / Ki / Kd [duty per rad/s]: 0.1947 / 1.958 1/s / 0.000142 s.
For a speed in counts/s multiply by 0.00449.

### Closed loop on the robot (`results/closed_loop/`)

| | fixed (CL=1) | scheduled (CL=2, 2 runs) |
|---|---|---|
| Steady error, all setpoints | <= 0.2 rad/s | <= 0.06 rad/s |
| Ripple at 28 rad/s (speed std / duty p-p) | 0.7 / 0.55: oscillates | 0.21 / 0.00 |
| 13 -> 20 settle (5 %) | 0.6-1.0 s | 0.25-0.28 s |
| 9 -> 13 overshoot | ~130 % | ~130 % |

The 9 -> 13 overshoot is the large-signal effect above (duty saturates, the
motor accelerates on its fast dynamics, then can only coast back). Open points
for the real controller: setpoint ramp or a smaller b0 on setpoint changes,
slow-decay drive, and the 0.45 rad/s speed quantisation at 10 ms (it moves the
duty by about +/-0.1 at the design-point gains).

## Older starting values (superseded)

First PI guess from the steps from rest, never tested in closed loop
(duty 0..1, speed in counts/s): feedforward 0.390 + v / 11711 (motor 1),
0.402 + v / 12157 (motor 2), Kp 8.1e-5 / 7.9e-5, Ki 7.9e-4 / 7.4e-4.
The feedforward offset is near the running threshold (~33 %), well below the
57-59 % breakaway duty (see `../../docs/motor_duty_threshold.txt`).

**The firmware stays in flash: every reset or power-up starts the motors after
3 s.** Keep the wheels off the ground, or finish with `DUTY=0 ./run.sh` to leave
a harmless build on the chip (this is what is on the robot now).
