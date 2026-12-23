# STM32 Nucleo-F446RE firmware

Everything that runs on the robot's STM32 Nucleo-F446RE, plus the host tools and bench records that go with it. The robot firmware is `mecanum_drive/`; the other projects are the learning steps that led up to it.

## Folder map

| Folder | What it is |
|---|---|
| [`mecanum_drive/`](mecanum_drive/) | The robot firmware: 4-motor PWM, quadrature encoders, per-wheel PI velocity control at 50 Hz, USART2 serial protocol to the Raspberry Pi, disarm-at-boot safety layer, 300 ms command watchdog, and crash and hang protection |
| [`tools/`](tools/) | Host-side Python scripts for talking to the firmware over USB serial: interactive console, telemetry monitor, step-response logger and plotter, USB-only protocol check |
| [`bench/`](bench/) | Dated bench sessions with raw data, plots and write-ups |
| [`nucleo_f446re_blink/`](nucleo_f446re_blink/) | First STM32CubeIDE project (Feb 2026): the CubeMX-generated Nucleo template, used to confirm the toolchain builds and flashes |
| [`led_blink/`](led_blink/) | GPIO output: toggles the green LED (LD2, PA5) every 100 ms |
| [`pwm_led_fade/`](pwm_led_fade/) | First timer PWM: TIM2_CH1 on PA5 fades LD2 in and out through 1000 duty steps |

## Firmware state reports

Each report is a full line-by-line audit of `mecanum_drive/` at one commit: clocks, timers, pins, interrupts, protocol and known issues. Older reports are kept unchanged as a record of how the firmware grew. Read the newest one for the current state.

| Date | Snapshot commit | Firmware state | Report |
|---|---|---|---|
| 2026-08-19 | `6109762` | Open-loop bring-up: 8 PWM channels, fixed forward/strafe test loop, no feedback, no serial | [FIRMWARE_STATE_REPORT.md](mecanum_drive/FIRMWARE_STATE_REPORT.md) |
| 2026-11-27 | `eb3b1be` | Closed-loop PI on all four wheels, encoders, USART2 protocol, arm/disarm with 300 ms watchdog | [FIRMWARE_STATE_REPORT_2026-11-27.md](mecanum_drive/FIRMWARE_STATE_REPORT_2026-11-27.md) |

## Bench sessions

| Date | Session |
|---|---|
| 2026-10-12 | [P-only velocity control sweep](bench/2026-10-12_p_control/) |
| 2026-10-19 | [PI velocity control](bench/2026-10-19_pi_control/) |
| 2026-12-23 | [Motor cut on a crash, reset on a hang](bench/2026-12-23_hang_protection/) |

ROS 2-side bench sessions (Nucleo serial bridge, hardware launch) live in [`ros2_ws/bench/`](../../../ros2_ws/bench/).
