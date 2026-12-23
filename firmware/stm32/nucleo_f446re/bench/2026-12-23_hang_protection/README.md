# D14: motor cut on a crash, reset on a hang (2026-12-23)

The 300 ms command watchdog is code inside the TIM6 interrupt, so it can only
act while the program runs. This session first proved on the bench that a
crashed Nucleo leaves its motor drivers enabled, then added two layers and
tested them. Result: a crash now drops the driver enables at once, and a frozen
board resets itself and comes back disarmed.

## Setup

- Nucleo-F446RE on USB, robot assembled, **battery unplugged (XT60 out)**. No
  motor had power, so these tests show the control signals, not wheels stopping.
- Host: `tools/serial_console.py`, sending an all-zero wheel command every
  100 ms as the heartbeat.
- R_EN measured on one driver's logic header with a UT33D+ (20 V DC range). LD2
  is the armed indicator. LD2 timings were judged by eye.
- Firmware before: `b647cc9`. Firmware after: `e152c59`.
- Failures were caused on purpose with a temporary blue-button test, listed
  below. It is not in any commit.

## Results

| Test | Firmware | What was done | Result |
|---|---|---|---|
| A | before | Healthy board, heartbeat stopped | LD2 off almost at once: the 300 ms watchdog works |
| B | before | Crash while armed | **R_EN stayed at 3.3 V and LD2 stayed on.** `disarm` got no reply, and stopping the heartbeat changed nothing |
| C | crash handler only | Crash while armed | **R_EN from 3.29 V to 0 V, LD2 off at once.** `arm` got no reply: safe, but dead until power-cycled |
| D | both layers | Armed and idle for 30 s | LD2 stayed on: no false reset |
| D | both layers | Freeze with interrupts off | LD2 off within about half a second. The next `arm` was answered with `S,ARMED`, without unplugging the board |
| E | final build | Arm, blue button, disarm | Normal replies. The button does nothing: the test code is gone |

## Why the old watchdog could not help

A crash (HardFault) outranks TIM6, and the generated handler was an empty
`while (1)`. TIM6 therefore never ran again, and neither did the watchdog
inside it. The PWM timers and the GPIO outputs are hardware and simply kept
their last state.

## What was added

| Layer | Covers | How |
|---|---|---|
| Crash handler | HardFault | `motors_emergency_off()` drives the eight enable pins LOW and sets the eight PWM duties to 0. It writes registers directly, because HAL handles in RAM cannot be trusted after a fault |
| Independent watchdog (IWDG) | Any stall of the main loop or TIM6 | A hardware countdown on its own clock resets the board. It is refreshed in one place: where the main loop handles the flag set by TIM6, so both must be alive |

The IWDG is set to 250 ms nominal. Its LSI clock may run from 17 to 47 kHz, so
the real limit lies between 170 and 470 ms, against a refresh every 20 ms. The
watchdog pauses while a debugger halts the core.

MemManage, BusFault and UsageFault are not enabled in this firmware, so they
all arrive as a HardFault.

## Reproducing the failures

This block went into the main loop after `process_rx()`:

```c
if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET)
{
  if (RCC->CSR & RCC_CSR_IWDGRSTF)
  {
    __builtin_trap();   /* crash: an undefined instruction */
  }
  __disable_irq();      /* freeze: no interrupt can help */
  while (1)
  {
  }
}
```

Tests B and C used only the `__builtin_trap()` line.

## Challenges

- **R_EN first read 0 V after the crash.** LD2 went off each time the probes
  approached the header. A crashed program cannot switch LD2 off, so the board
  was being reset. The likely cause is a probe touching a neighbouring pin: with
  steady probes the reading was 3.3 V and LD2 stayed on.
- **The console's `[sent]` lines looked like replies.** They come from the host.
  Only `[STATUS]` and `[ACK]` come from the board, and their absence is what
  shows the crash.

## Not tested yet

- Wheels under battery power: a crash and a freeze with the wheels turning, on
  the stand, before the first floor drive.
- Recovery from a crash with both layers was not recorded clearly enough to
  count as proven. Only recovery from a freeze is.
- `nucleo_bridge` after a board reset: the board comes back disarmed, so the
  launch has to be restarted.

## Files

| File | Content |
|---|---|
| `data/test_a_normal.txt` | Test A console log |
| `data/test_b_crash_old.txt`, `data/test_b_voltage_old.txt` | Test B, two runs; R_EN was measured in the second |
| `data/test_c_crash_new.txt` | Test C console log |
| `data/test_d_watchdog.txt` | Test D console log |
| `data/test_e_final.txt` | Test E console log |
