# pid_tune: open-loop step response test

Bare-metal firmware that applies a duty step to both motors and logs both
encoders. HAL drivers and timer setup (`tim.c`) come from `../stm32`.

| Timer | Use |
|---|---|
| TIM3 | PWM 20 kHz. Forward = CH1 (AIN1) and CH4 (BIN1) |
| TIM2, TIM4 | Encoder 1 (motor A), encoder 2 (motor B) |
| TIM1 | Sampling interrupt, every 5 ms |
| SysTick | HAL tick (no RTOS) |

Sequence: reset, 3 s wait (LED blinks), duty step, 5 s of logging (LED on),
motors off, `log_ready()`.

`float g_log[1001][3]` = time [ms], encoder 1 [counts], encoder 2 [counts].
Counts are cumulative from the step. It uses about 12 KB of the 20 KB RAM;
1 ms sampling would need 60 KB.

## Run (ST-Link on J3)

    ./run.sh            # 100 % duty
    DUTY=60 ./run.sh    # other duty
    DUTY=0 ./run.sh     # dry run, motors stay off

Output: `data/step_duty<duty>_<date>.csv`.

**The firmware stays in flash: every reset or power-up starts the motors after
3 s.** Keep the wheels off the ground, or finish with `DUTY=0 ./run.sh` to leave
a harmless build on the chip.
