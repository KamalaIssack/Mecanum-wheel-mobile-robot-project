# Firmware State Report: `mecanum_drive` (Nucleo-F446RE), closed-loop PI state

| Field | Value |
|---|---|
| Date | 2026-11-27 (audit started 10:42 UTC+3) |
| Snapshot commit | `eb3b1be` "docs: add the Apache-2.0 LICENSE and finish the README License section" |
| Branch | `main`, level with `origin/main` (both `eb3b1be1524cd381260ad1f7ddcdd63b93bb4657` after `git fetch origin`) |
| Last firmware source change | `47b3292` "feat(firmware): PI wheel velocity control with integral clamp and D telemetry" (2026-10-20) |
| Method | Full line-by-line read, read-only audit. Nothing was built, flashed or measured. |

Previous snapshot: FIRMWARE_STATE_REPORT.md (commit 6109762, open-loop bring-up state)

All `file:line` references are relative to `firmware/stm32/nucleo_f446re/mecanum_drive/` unless they start with another top-level path.

---

## 0. At a glance

**What it does.** At boot the board is disarmed: all PWM at 0 and all eight BTS7960 enable pins LOW. TIM6 fires at 50 Hz. On each tick it reads four hardware quadrature encoders (TIM1, TIM8, TIM5, TIM2), converts the count deltas into wheel speeds in rad/s, runs the command watchdog, and then runs a per-wheel feedforward plus PI velocity loop that drives eight PWM channels on TIM3 and TIM4. A host on USART2 (the ST-LINK virtual COM port) arms the board, sets gains and streams wheel-speed targets. The board streams measured speeds and integral terms back on every tick.

| Item | Value |
|---|---|
| Clock | HSI 16 MHz internal RC -> PLL -> SYSCLK 180 MHz (HSE is not used) |
| Control loop | TIM6 update IRQ, 50.0 Hz nominal (20 ms). Bench logs show it about 1.2 to 1.3% fast because of the HSI. |
| PWM | TIM3 and TIM4, 1000 Hz, 1000 steps (CCR 0 to 999), software ceiling at 300 (30% duty) |
| Serial | USART2, 115200 8N1, oversampling 16, no flow control. RX: one interrupt per byte into a 128-byte ring. TX: blocking `HAL_UART_Transmit` from the main loop. |
| Watchdog | Trips when more than 300 ms pass with no valid `C` line while armed. It is checked every 20 ms, so in practice it trips 301 to about 320 ms after the last command. The trip latches until the next `E,1`. |
| Gains at boot | Kp = 0, Ki = 0 (pure open-loop feedforward). Bench-chosen set: Kp 10, Ki 100. |
| Clamps | integral +/-60 duty counts; duty +/-300; command +/-42 rad/s (out-of-range commands are rejected); Kp 0 to 80; Ki 0 to 400 |
| Feedforward | 23.85 duty counts per rad/s |

| Command (host -> board) | Meaning |
|---|---|
| `E,1` | Arm (enables HIGH, LED on, targets and integrals cleared). Reply `S,ARMED`. |
| `E,0` | Disarm (PWM 0, enables LOW, LED off). Reply `S,DISARMED`. |
| `C,fl,fr,rl,rr` | Wheel targets in rad/s. Feeds the watchdog. Reply `A,fl,fr,rl,rr`. Accepted even while disarmed. |
| `K,kp` | Set Kp (disarmed only). Reply `A,K,kp`. |
| `I,ki` | Set Ki (disarmed only). Reply `A,I,ki`. |

| Message (board -> host) | Meaning |
|---|---|
| `V,fl,fr,rl,rr` | Measured wheel speeds in rad/s, once per tick (50 Hz), forward positive |
| `D,ifl,ifr,irl,irr` | Integral terms in duty counts, right after every `V` |
| `A,...` | Acknowledgement of a `C`, `K` or `I` |
| `S,ARMED` / `S,DISARMED` / `S,TIMEOUT` | State changes |

**LD2 (PA5):** ON = armed, OFF = disarmed. **At boot:** disarmed, Kp = Ki = 0, targets 0, LED off, telemetry streaming.

---

## 1. Scope and method

**Snapshot:** `eb3b1be` on `main`. `git status` was clean and `main` was level with `origin/main` after `git fetch origin`.

### Files read in full

| Path (under `mecanum_drive/` unless noted) | Lines | Class |
|---|---|---|
| `mecanum_drive.ioc` | 323 | CubeMX-generated configuration |
| `Core/Inc/main.h` | 99 | CubeMX-generated (pin labels), USER CODE sections empty |
| `Core/Inc/stm32f4xx_hal_conf.h` | 495 | CubeMX-generated configuration |
| `Core/Inc/stm32f4xx_it.h` | 68 | CubeMX-generated |
| `Core/Src/main.c` | 1316 | Application source (all hand-written logic is in its USER CODE sections). The rest is CubeMX-generated init. |
| `Core/Src/stm32f4xx_hal_msp.c` | 535 | CubeMX-generated configuration, USER CODE sections empty |
| `Core/Src/stm32f4xx_it.c` | 232 | CubeMX-generated, USER CODE sections empty |
| `Core/Src/syscalls.c` | 176 | Toolchain boilerplate |
| `Core/Src/sysmem.c` | 79 | Toolchain boilerplate |
| `Core/Src/system_stm32f4xx.c` | 747 | Vendor CMSIS boilerplate (the external-memory code at lines 268 to 747 is compiled out because `DATA_IN_ExtSRAM` and `DATA_IN_ExtSDRAM` are commented out at lines 79 and 85) |
| `Core/Startup/startup_stm32f446retx.s` | 538 | Toolchain boilerplate (read for the reset path and weak vectors) |
| `STM32F446RETX_FLASH.ld` | 188 | Toolchain boilerplate (read for stack and heap) |
| `STM32F446RETX_RAM.ld` | 188 | Toolchain boilerplate (diffed against the FLASH script: it differs only in placing sections in RAM) |
| `FIRMWARE_STATE_REPORT.md` | 223 | Previous report (cross-reference only) |

Cross-reference only (they describe tests, not code):

| Path (under `firmware/stm32/nucleo_f446re/`) | Lines |
|---|---|
| `bench/2026-10-12_p_control/README.md` | 232 |
| `bench/2026-10-19_pi_control/README.md` | 294 |
| `tools/serial_monitor.py` | 39 |
| `tools/serial_console.py` | 89 |
| `tools/step_logger.py` | 446 |
| `tools/plot_step.py` | 331 |
| `tools/i_check.py` | 144 |

No other README exists under `firmware/stm32/nucleo_f446re/` (checked with `find -iname 'README*'`). For the HSI drift and the watchdog trips, the only records are outside the firmware folder: `ros2_ws/bench/2026-11-01_nucleo_bridge/README.md`, `ros2_ws/bench/2026-11-18_hardware_launch/README.md` and the root `README.md`. I quote these where relevant and label them as such.

### Classification of `git ls-files firmware/stm32/nucleo_f446re/mecanum_drive/`

The tracked set is exactly the 14 files listed above. **Nothing else is tracked:**

- `Drivers/` (vendor HAL and CMSIS) is git-ignored by `.gitignore:141` (`**/Drivers/`), so 0 vendor files are tracked.
- `.project`, `.cproject` and `.mxproject` are git-ignored by `.gitignore:84`, `:85` and `:88`. The compiler flags, optimisation level and newlib-nano float-printf setting are therefore **not determinable from source** (see section 16).

### Out of scope

`Drivers/` (vendor HAL, and not in the repo anyway), the sibling projects `led_blink/`, `nucleo_f446re_blink/` and `pwm_led_fade/`, the bench CSV and PNG data, and all ROS 2 code. Physical wiring, motor and encoder datasheets, and measured behaviour are not determinable from source. Where a bench README covers them I cite it.

---

## 2. Clock tree

Configured in `SystemClock_Config()` (`Core/Src/main.c:388-436`) and mirrored in the `.ioc` RCC block (`mecanum_drive.ioc:204-248`).

| Stage | Setting | file:line | Value |
|---|---|---|---|
| Oscillator | `RCC_OSCILLATORTYPE_HSI`, `HSIState ON`, default calibration | `Core/Src/main.c:401-403` | 16 MHz (`HSI_VALUE`, `Core/Inc/stm32f4xx_hal_conf.h:112`) |
| PLL source | `RCC_PLLSOURCE_HSI` | `Core/Src/main.c:405` | |
| PLLM | 8 | `Core/Src/main.c:406`, `.ioc:228` | VCO in = 16 / 8 = **2 MHz** |
| PLLN | 180 | `Core/Src/main.c:407`, `.ioc:229` | VCO out = 2 x 180 = **360 MHz** |
| PLLP | DIV2 | `Core/Src/main.c:408` | SYSCLK = 360 / 2 = **180 MHz** |
| PLLQ, PLLR | 2, 2 | `Core/Src/main.c:409-410` | 360 / 2 = 180 MHz each (no USB, SDIO or I2S in use, so this is harmless) |
| Voltage scale and Over-Drive | Scale 1 + `HAL_PWREx_EnableOverDrive()` | `Core/Src/main.c:396`, `:418` | required for 180 MHz |
| SYSCLK source | PLLCLK | `Core/Src/main.c:427` | 180 MHz |
| AHB (HCLK) | DIV1 | `Core/Src/main.c:428` | **180 MHz** |
| APB1 | DIV4 | `Core/Src/main.c:429` | 180 / 4 = **45 MHz**. Timer clock x2 (prescaler is not 1) = **90 MHz** |
| APB2 | DIV2 | `Core/Src/main.c:430` | 180 / 2 = **90 MHz**. Timer clock x2 = **180 MHz** |
| Flash latency | 5 WS | `Core/Src/main.c:432`, `.ioc:214` | |

The `.ioc` agrees: `APB1Freq_Value=45000000`, `APB1TimFreq_Value=90000000`, `APB2Freq_Value=90000000`, `APB2TimFreq_Value=180000000`, `VCOInputFreq_Value=2000000`, `VCOOutputFreq_Value=360000000` (`.ioc:206-210`, `:244-245`). The `.ioc` has no explicit PLL-source key, and its 2 MHz VCO input is only consistent with HSI / 8, so the `.ioc` and the code agree on HSI.

`.ioc:218` still carries `RCC.HSE_VALUE=8000000`, `hal_conf.h:99` defines `HSE_VALUE 8000000U`, and PH0/PH1 are locked as `RCC_OSC_IN/OUT` (`.ioc:166-169`). None of these has any effect: HSE is never enabled. **The code runs on HSI.**

### What HSI means for accuracy

Everything is derived from the one HSI oscillator: the TIM6 control tick, the SysTick millisecond counter behind the watchdog, the PWM frequency, and the USART2 baud rate.

- **Control tick.** The velocity conversion assumes exactly 20 ms per tick (`TICK_SECONDS 0.02f`, `Core/Src/main.c:40`). If the tick really runs fast, each reported speed is low by that factor. The loop then regulates the board's own reading, so the real wheel speed is high by the same factor.
- **Baud rate.** USART2 runs from PCLK1 = 45 MHz, which also comes from HSI. Any HSI error shows up as a baud error on the ST-LINK side, which has its own clock.
- **Tolerance figure.** I am not quoting an HSI accuracy figure. It is in the STM32F446 datasheet (DS10693, HSI electrical characteristics) and should be checked there. It cannot be cited from the repo.

**The parked 1.3% issue is recorded, but not in any firmware bench README.** Neither `firmware/stm32/nucleo_f446re/bench/*/README.md` mentions it. It is recorded in:

- `ros2_ws/bench/2026-11-01_nucleo_bridge/README.md:117-121`: 278 and 279 logger rows against a predicted 278.6. "The Nucleo's internal HSI clock running about 1.3% fast ... the real wheel speed is about 4.05 rad/s."
- `ros2_ws/bench/2026-11-01_nucleo_bridge/README.md:213-215`: "Fixing it (HSI to HSE bypass) is deliberately parked, not forgotten."
- `ros2_ws/bench/2026-11-18_hardware_launch/README.md:71`: `/wheel_speeds` at 50.62 to 50.65 Hz per launch, "about 1.2 to 1.3% fast".
- Root `README.md:400`.

Arithmetic, if the clock is 1.3% fast: tick rate 50 x 1.013 = 50.65 Hz, which matches the 50.62 to 50.65 Hz measured. True speed at a 4 rad/s command is 4 x 1.013 = 4.05 rad/s. The watchdog's 300 ms is 300 / 1.013 = about 296 ms of real time. The real baud rate is about 115089.5 x 1.013 = about 116586 Bd, which is +1.20% against an exact 115200 (see section 9 for the 115089.5 figure). The link works on the bench. Whether it has margin against the USART receiver tolerance should be checked against the RM0390 "receiver tolerance to clock deviation" table. I do not quote that figure here.

---

## 3. Peripheral inventory

`.ioc` IP list: `Mcu.IPNb=11`, made up of NVIC, RCC, SYS, TIM1, TIM2, TIM3, TIM4, TIM5, TIM6, TIM8 and USART2 (`.ioc:9-20`). The code instantiates the same set (handles at `Core/Src/main.c:96-104`).

| Instance | Role | Mode | Clock bus (timer clock) | Init function | file:line |
|---|---|---|---|---|---|
| RCC / PWR / FLASH | Clock tree | HSI + PLL 180 MHz | n/a | `SystemClock_Config` | `Core/Src/main.c:388` |
| SYS | Debug + timebase | SWD (PA13/PA14), SysTick | n/a | `HAL_Init`, `HAL_MspInit` | `Core/Src/main.c:265`, `Core/Src/stm32f4xx_hal_msp.c:65` |
| GPIOA/B/C/H | Enables, LED, button | see section 10 | AHB1 | `MX_GPIO_Init` | `Core/Src/main.c:834` |
| TIM1 | FL encoder (M1) | Encoder TI12, 16-bit | APB2 (180 MHz) | `MX_TIM1_Init` | `Core/Src/main.c:443` |
| TIM2 | RR encoder (M4) | Encoder TI12, 32-bit | APB1 (90 MHz) | `MX_TIM2_Init` | `Core/Src/main.c:493` |
| TIM3 | FL + FR PWM | PWM1 x 4 channels | APB1 (90 MHz) | `MX_TIM3_Init` | `Core/Src/main.c:542` |
| TIM4 | RL + RR PWM | PWM1 x 4 channels | APB1 (90 MHz) | `MX_TIM4_Init` | `Core/Src/main.c:603` |
| TIM5 | RL encoder (M3) | Encoder TI12, 32-bit | APB1 (90 MHz) | `MX_TIM5_Init` | `Core/Src/main.c:664` |
| TIM6 | 50 Hz control tick | Basic timer, update IRQ | APB1 (90 MHz) | `MX_TIM6_Init` | `Core/Src/main.c:713` |
| TIM8 | FR encoder (M2) | Encoder TI12, 16-bit | APB2 (180 MHz) | `MX_TIM8_Init` | `Core/Src/main.c:751` |
| USART2 | Host link (ST-LINK VCP) | Async 115200 8N1, IT RX | APB1 (PCLK1 45 MHz) | `MX_USART2_UART_Init` | `Core/Src/main.c:801` |
| NVIC | IRQs for TIM6 and USART2 | Priority group 0 | n/a | MSP functions | `Core/Src/stm32f4xx_hal_msp.c:75`, `:249-250`, `:492-493` |

**HAL modules enabled** (`Core/Inc/stm32f4xx_hal_conf.h:38-90`): TIM, UART, GPIO, EXTI, DMA, RCC, FLASH, PWR, CORTEX. Every other module is commented out, including I2C (`:56`), SPI (`:65`), ADC (`:41`) and IWDG (`:58`). The DMA module is compiled in, but no DMA stream is used anywhere (see below).

**Not used (checked):** no DMA (no `hdma` or `DMA` string in `Core/`; `NVIC.ForceEnableDMAVector=true` at `.ioc:67` is only a CubeMX flag), no ADC, no I2C, no SPI, no IWDG or WWDG, no RTC, no USB, no CAN.

**Still free peripherals on the F446RE:** TIM7, TIM9, TIM10, TIM11, TIM12, TIM13, TIM14; USART1, USART3, UART4, UART5, USART6; I2C1, I2C2, I2C3, FMPI2C1; SPI1, SPI2, SPI3, SPI4; ADC1/2/3; DAC; CAN1/2; all DMA1 and DMA2 streams; IWDG and WWDG; RTC. (This list of peripherals is the F446 family from memory of RM0390. Their absence from this project is verified from the `.ioc` IP list and `hal_conf.h`.)

---

## 4. Timers

Timer frequency formula: f = f_TIMclk / ((PSC + 1) x (ARR + 1)).

### TIM3 and TIM4: motor PWM

| Field | TIM3 | TIM4 |
|---|---|---|
| Mode | PWM generation CH1 to CH4 | PWM generation CH1 to CH4 |
| PSC | 89 (`Core/Src/main.c:556`, `.ioc:297`) | 89 (`:617`, `.ioc:304`) |
| ARR | 999 (`:558`, `.ioc:296`) | 999 (`:619`, `.ioc:303`) |
| Counter mode | Up (`:557`) | Up (`:618`) |
| Clock division | DIV1 (`:559`) | DIV1 (`:620`) |
| Auto-reload preload | Disabled (`:560`) | Disabled (`:621`) |
| OC mode / polarity / fast | PWM1, HIGH, fast off, pulse 0 (`:571-574`) | same (`:632-635`) |
| Compare preload | Not set explicitly in tracked code. In the vendor HAL source, `HAL_TIM_PWM_ConfigChannel` sets OCxPE, but `Drivers/` is not tracked, so this is not verifiable from the repo. | same |
| Interrupts | None (`HAL_TIM_PWM_Start`, not `_IT`, at `Core/Src/main.c:290-297`) | None |
| Pins | `HAL_TIM_MspPostInit` (`Core/Src/stm32f4xx_hal_msp.c:262-292`) | (`:293-316`) |

PWM frequency = 90,000,000 / (90 x 1000) = **1000 Hz**. Counter tick = 90 / 90 MHz = 1 us. Duty step = 1/1000 = 0.1%. Because the mode is PWM1 with CCR = duty, duty% = CCR / 1000. The ceiling of 300 gives 30.0%.

### TIM1, TIM8 (16-bit), TIM5 and TIM2 (32-bit): encoders

| Field | TIM1 (FL) | TIM8 (FR) | TIM5 (RL) | TIM2 (RR) |
|---|---|---|---|---|
| Init | `main.c:443-486` | `main.c:751-794` | `main.c:664-706` | `main.c:493-535` |
| Width / ARR | 16-bit, 65535 (`:459`) | 16-bit, 65535 (`:767`) | 32-bit, 4294967295 (`:680`) | 32-bit, 4294967295 (`:509`) |
| PSC | 0 (`:457`) | 0 (`:765`) | 0 (`:678`) | 0 (`:507`) |
| Counter mode | Up (direction is set by the encoder logic) | Up | Up | Up |
| Repetition counter | 0 (`:461`) | 0 (`:769`) | n/a | n/a |
| Auto-reload preload | Disabled (`:462`) | Disabled (`:770`) | Disabled (`:682`) | Disabled (`:511`) |
| Encoder mode | TI12 (`:463`) | TI12 (`:771`) | TI12 (`:683`) | TI12 (`:512`) |
| IC1/IC2 polarity | Rising / Rising (`:464`, `:468`) | (`:772`, `:776`) | (`:684`, `:688`) | (`:513`, `:517`) |
| IC selection / prescaler | DirectTI, DIV1 | same | same | same |
| IC1/IC2 filter | 15 / 15 (`:467`, `:471`; `.ioc:284-285`) | 15 / 15 (`:775`, `:779`; `.ioc:313-314`) | 15 / 15 (`:687`, `:691`; `.ioc:306-307`) | 15 / 15 (`:516`, `:520`; `.ioc:288-289`) |
| Timer clock (f_DTS, CKD = DIV1) | 180 MHz | 180 MHz | 90 MHz | 90 MHz |
| Interrupts | None (`HAL_TIM_Encoder_Start`, `Core/Src/main.c:304-307`) | None | None | None |

**Resolution:** in TI12 mode the counter counts every edge on both channels (x4). With "Rising" polarity on both inputs, neither input is inverted. Counts per wheel revolution come from the code constant (section 6).

**Input filter:** filter value 15 (binary 1111) means f_SAMPLING = f_DTS / 32 with N = 8. This comes from the IC1F encoding in the reference manual and should be checked against RM0390.

- TIM1/TIM8: 180 MHz / 32 = 5.625 MHz, so 8 samples = **1.42 us** minimum stable level.
- TIM2/TIM5: 90 MHz / 32 = 2.8125 MHz, so 8 samples = **2.84 us**.

At the largest accepted command (42 rad/s), the count rate is 42 / 0.33521 x 50 = about 6265 counts/s, so about 160 us between edges. Either filter is far below that.

### TIM6: control tick

| Field | Value | file:line |
|---|---|---|
| Mode | Basic timer, internal clock (`VP_TIM6_VS_ClockSourceINT`) | `.ioc:320-321` |
| PSC | 8999 | `Core/Src/main.c:726`, `.ioc:311` |
| ARR | 199 | `Core/Src/main.c:728`, `.ioc:310` |
| Counter mode | Up | `:727` |
| Auto-reload preload | Disabled | `:729` |
| Interrupt | Update IRQ via `HAL_TIM_Base_Start_IT` | `Core/Src/main.c:312` |
| NVIC | `TIM6_DAC_IRQn`, priority 0/0 | `Core/Src/stm32f4xx_hal_msp.c:249-250` |

Counter clock = 90 MHz / 9000 = 10 kHz. f = 90,000,000 / (9000 x 200) = **50.0 Hz**, so the period is **20.0 ms** nominal. On HSI the bench measures about 50.6 Hz (section 2).

### Others

TIM7 and TIM9 to TIM14 are not configured: there is no handle, no `.ioc` entry and no clock enable (checked in `Core/Src/main.c:96-104`, the `.ioc` IP list, and `stm32f4xx_hal_msp.c`). SysTick is the HAL 1 ms timebase (`Core/Src/stm32f4xx_it.c:184-189`).

---

## 5. Motor PWM map

| Motor | Wheel | Timer | RPWM (forward) ch / pin | LPWM (reverse) ch / pin | REN pin | LEN pin |
|---|---|---|---|---|---|---|
| M1 | FL | TIM3 | CH1 / PA6 | CH2 / PA7 | PC0 | PC1 |
| M2 | FR | TIM3 | CH3 / PB0 | CH4 / PB1 | PC2 | PC3 |
| M3 | RL | TIM4 | CH1 / PB6 | CH2 / PB7 | PC8 | PC9 |
| M4 | RR | TIM4 | CH3 / PB8 | CH4 / PB9 | PC10 | PC11 |

Sources: channel use at `Core/Src/main.c:1036-1039`; pins at `Core/Src/stm32f4xx_hal_msp.c:269-311` (AF2, push-pull, no pull, low speed); enable pins at `Core/Inc/main.h:64-89`.

"Forward" here means the RPWM channel carries the duty. Whether that physically turns the wheel forward is not determinable from source. The bench READMEs report forward-positive behaviour with these sign constants, for example `bench/2026-10-12_p_control/README.md:157-160`.

### `motor_set()` as coded (`Core/Src/main.c:936-965`)

1. **Arm gate.** If `motors_armed == 0`, both channels' CCR are set to 0 and the function returns (`:941-946`). It does not touch the enable pins.
2. **Magnitude.** `duty = |speed|` as `uint16_t` (`:947`).
3. **Ceiling clamp.** `if (duty > DUTY_CEILING) duty = DUTY_CEILING`, so at most 300 (`:948`).
4. **Direction.**
   - `speed > 0`: RPWM = duty, LPWM = 0 (`:950-954`).
   - `speed < 0`: RPWM = 0, LPWM = duty (`:955-959`).
   - `speed == 0`: both 0 (`:960-964`).
5. The parameters `en_port`, `ren_pin` and `len_pin` are accepted but **never used**. The enables are switched only by `motors_arm()` and `motors_disarm()`.

Duty range in use: -300 to +300 counts out of 1000 (+/-30%). Upstream, `wheel_duty()` also clamps to +/-300 in float before the `int16_t` cast (`:1017-1020`), so the ceiling is applied twice.

**At zero.** While armed with speed 0, both PWM lines are LOW and both enables are HIGH. What the BTS7960 does in that state (brake or coast) is not determinable from source. While disarmed, both PWM lines are LOW and both enables are LOW.

`mecanum_drive()` (`:967-978`) still exists but **is never called** (the only references are its prototype at `:221` and a comment at `:1027`). It is dead code.

---

## 6. Encoder map

| Wheel | Timer | CH1 pin (AF) | CH2 pin (AF) | Mode | Counter width | DIR constant | Delta cast |
|---|---|---|---|---|---|---|---|
| FL (M1) | TIM1 | PA8 (AF1) | PA9 (AF1) | TI12 | 16-bit | `DIR_FL = -1` (`main.c:82`) | `int16_t` (`:1068`) |
| FR (M2) | TIM8 | PC6 (AF3) | PC7 (AF3) | TI12 | 16-bit | `DIR_FR = +1` (`:83`) | `int16_t` (`:1069`) |
| RL (M3) | TIM5 | PA0 (AF2) | PA1 (AF2) | TI12 | 32-bit | `DIR_RL = -1` (`:84`) | `int32_t` (`:1070`) |
| RR (M4) | TIM2 | PA15 (AF1) | PB3 (AF1) | TI12 | 32-bit | `DIR_RR = +1` (`:85`) | `int32_t` (`:1071`) |

Pin and AF sources: `Core/Src/stm32f4xx_hal_msp.c:106-111` (TIM1), `:131-143` (TIM2), `:162-167` (TIM5), `:186-191` (TIM8). All are AF push-pull with no pull resistor and low speed.

The encoder inputs have **no internal pull-ups**. Whether the encoder board has its own pull-ups is not determinable from source.

**Counts per wheel revolution:** `COUNTS_PER_REV 937.2f` (`main.c:38`). The comment at `:37` says "11 PPR x 4 (quadrature) x 21.3 gear ratio": 11 x 4 x 21.3 = **937.2**. The PPR and gear ratio are physical facts that are not determinable from source.

**DIR sign.** It is applied once, to the per-tick delta in the TIM6 callback (`:1068-1071`). It is not applied to the raw counts `enc_*`, which stay raw. The comment at `:77-81` says the left-side encoders read negative on a forward roll, and the sign is fixed in firmware rather than by swapping wires.

**Wraparound.**

- The raw counters are read as `uint32_t` (`:1048-1051`). The unsigned difference `enc - enc_prev` is cast to the timer's signed width.
- For TIM1 and TIM8, `(int16_t)(uint32 difference)` keeps the low 16 bits. This decodes correctly as long as fewer than 32768 counts pass in one tick. At 42 rad/s it is 125.3 counts per tick.
- For TIM5 and TIM2, the `int32_t` cast handles the 32-bit wrap. At 42 rad/s, a 32-bit counter needs 2^32 / 6265 counts/s = about 7.9 days to wrap.

**Velocity** (`:1073-1076`): `vel = delta x TWO_PI / COUNTS_PER_REV / TICK_SECONDS`.

- Factor = 6.283185 / 937.2 / 0.02 = **0.335210 rad/s per count per tick**. With an exact 2π the factor is 0.335210484; the coded factor is 0.335210467, so the truncation error is negligible.
- Quantisation is therefore 0.335 rad/s per count. 4 rad/s is 11.93 counts per tick.

**Scheduling.** `encoders_read_raw()` (`:1046-1052`) is called only from the TIM6 callback (`:1063`). The comment at `:109-110` ("updated each loop") is stale: the counts are updated every 20 ms in the ISR.

---

## 7. Control loop

### What runs in the TIM6 period-elapsed callback, in order (`Core/Src/main.c:1059-1101`)

1. Guard: act only if `htim->Instance == TIM6` (`:1061`).
2. Read all four CNT registers into `enc_*` (`:1063`, which calls `:1046-1052`).
3. Compute the signed, DIR-corrected deltas (`:1068-1071`).
4. Convert to `vel_fl..vel_rr` in rad/s (`:1073-1076`).
5. Store the new counts as `enc_*_prev` (`:1079-1082`).
6. Set `tx_ready = 1` (`:1085`).
7. Watchdog: if armed and `HAL_GetTick() - last_cmd_ms > 300`, call `motors_disarm()` and set `status_event = STATUS_TIMEOUT` (`:1090-1094`).
8. `apply_velocity_control()` (`:1098`, which is `:1029-1040`). It calls `wheel_duty()` for each wheel, then `motor_set()` for each wheel.

### Controller law, per wheel (`wheel_duty`, `:989-1021`)

| Term | As coded | Units | Line |
|---|---|---|---|
| Error | `e = target - measured` | rad/s | `:991` |
| Integrator reset | `if (!motors_armed \|\| target == 0.0f) integ = 0` | | `:1000-1003` |
| Integrator update | `i = integ + ki * e * TICK_SECONDS`, clamp to +/-`I_LIMIT`, store | duty counts | `:1009-1012` |
| Output | `d = DUTY_PER_RAD_S * target + kp * e + integ` | duty counts | `:1015` |
| Output clamp | `d` clamped to +/-`DUTY_CEILING` (float) | duty counts | `:1017-1018` |
| Cast | `(int16_t)d`, truncates toward zero | | `:1020` |

| Gain or limit | Value at boot | Units | Line |
|---|---|---|---|
| Feedforward | 23.85 (fixed) | duty counts per rad/s | `:52` |
| Kp | 0.0 | duty counts per rad/s of error | `:166` |
| Ki | 0.0 | duty counts per (rad/s x s) | `:171` |
| Integral clamp | +/-60.0 | duty counts | `:75` |
| Duty ceiling | +/-300 | counts of 1000 | `:48` |

- **Feedforward check.** The comment at `:50-51` derives the gain as 999 / 41.89 = 23.848. 400 RPM is 400 x 2π / 60 = 41.888 rad/s.
- **No derivative term.** The comment at `:51` says "the PID corrects", but no D term exists. The `D,...` telemetry line carries integrals, not a derivative.
- **Anti-windup** is by clamping the integrator **state** to +/-60 (`:1010-1011`). There is no conditional integration and no back-calculation when the output saturates at +/-300. A saturated wheel therefore still winds up to the 60 clamp. Bench-verified per `bench/2026-10-19_pi_control/README.md:176-188`: during a 15 rad/s lead the integral sits flat at +60.
- **What resets the integrator:**
  - any tick while disarmed (`:1000`);
  - a target of exactly 0.0 (`:1000`). This works for "-0" too, because -0.0f == 0.0f;
  - `motors_disarm()` (`:912-915`), which `motors_arm()` also calls (`:924`).
  - A sign reversal does **not** reset it (comment at `:998-999`).
- **While disarmed.** `wheel_duty()` still computes a duty from the targets, including any target received while disarmed. The integrators are held at 0, and `motor_set()` writes 0 to both channels (`:941-946`). Telemetry keeps streaming.
- **Gain changes** are possible only while disarmed (`:1215`), and gains survive disarm (`:165`, `:170`).

### Pseudo-code mirroring the code

```c
// TIM6 ISR, every 20 ms
enc = read CNT of TIM1, TIM8, TIM5, TIM2
d_fl = DIR_FL * (int16_t)(enc_fl - prev_fl)    // int32_t for RL, RR
vel_x = d_x * 6.283185 / 937.2 / 0.02
prev = enc
tx_ready = 1
if (armed && now_ms - last_cmd_ms > 300) { motors_disarm(); status_event = TIMEOUT; }
for each wheel x:
    e = target_x - vel_x
    if (!armed || target_x == 0) integ_x = 0
    else integ_x = clamp(integ_x + ki * e * 0.02, -60, +60)
    d = clamp(23.85 * target_x + kp * e + integ_x, -300, +300)
    motor_set(x, (int16_t)d)        // writes 0 unless armed; ceiling 300 again
```

---

## 8. Safety layer

**State at boot.**

- `motors_armed = 0` (`:202`).
- `MX_GPIO_Init` drives all eight enable pins LOW (`:848-849`) and LD2 LOW (`:852`).
- All CCRs start at 0 (`Pulse = 0`, `:572`, `:633`).
- The PWM timers are started, so their outputs run at 0% duty (`:290-297`).
- Targets, gains and integrals are all 0 (`:157-179`).
- `motors_arm()` is never called at boot.

### State machine

```mermaid
stateDiagram-v2
    [*] --> DISARMED : reset
    DISARMED --> ARMED : E,1 (motors_arm)
    ARMED --> ARMED : E,1 (re-arm, targets cleared)
    ARMED --> DISARMED : E,0 (motors_disarm)
    ARMED --> DISARMED : TIM6 sees no valid C for more than 300 ms (S,TIMEOUT)
    DISARMED --> DISARMED : E,0 / C / K / I
```

| State | Event | Next state | Side effects | Reply |
|---|---|---|---|---|
| DISARMED | `E,1` | ARMED | `motors_disarm()` first (all CCR 0, enables LOW, targets 0, integrals 0, LED off), then all enables HIGH, `last_cmd_ms = now`, `armed = 1`, LED on (`:922-934`) | `S,ARMED` (`:1197`) |
| ARMED | `E,1` | ARMED | Same as above. Targets and integrals are cleared and the enables pulse LOW then HIGH, so the wheels stop until the next `C`. | `S,ARMED` |
| ARMED | `E,0` | DISARMED | `motors_disarm()` (`:885-919`) | `S,DISARMED` (`:1198`) |
| DISARMED | `E,0` | DISARMED | `motors_disarm()` again (idempotent) | `S,DISARMED` |
| ARMED | valid `C` | ARMED | targets updated, `last_cmd_ms = now` (`:1174-1181`) | `A,...` |
| DISARMED | valid `C` | DISARMED | targets updated and stamp refreshed, but no motion: `motor_set` gates on armed. Targets are cleared at the next arm. | `A,...` |
| ARMED | no valid `C` for more than 300 ms | DISARMED (latched) | `motors_disarm()` from the ISR (`:1092`) | `S,TIMEOUT` (`:1093`, sent from the main loop) |
| any | `K`/`I` | same | accepted only while disarmed (`:1215`) | `A,K,..` / `A,I,..` or silence |

**How arming is requested.** Only an `E` line whose third character is `'1'` arms (`:1197`). No velocity command can arm. "Latching" means that after a watchdog trip or `E,0`, further `C` lines are acked but never move the wheels until a new `E,1`.

**What disarm does** (`:885-919`, in this order):

1. `motors_armed = 0`.
2. All 8 CCRs = 0.
3. All 8 enable pins LOW.
4. All targets = 0.
5. All integrators = 0.
6. LD2 LOW.

The timers keep running at 0% duty. Gains are kept.

**Watchdog.** `CMD_TIMEOUT_MS = 300u` (`:188`), measured with `HAL_GetTick()` (SysTick, 1 ms) against `last_cmd_ms`. The comparison is strictly greater than (`:1090`), so the trip needs at least 301 elapsed ticks. It is evaluated only every 20 ms, so it fires 301 to about 320 ms after the last valid `C`. 300 / 20 = 15 control ticks. In HSI-real time that is about 296 ms (section 2). Only **valid** `C` lines feed it: `E`, `K`, `I` and rejected `C` lines do not (`:1162-1164`).

**LD2.** ON whenever `motors_armed` was set by `motors_arm()` (`:933`). OFF on boot and on every disarm (`:852`, `:918`). There is no blink pattern and no separate indication for a timeout.

**Host silent or USB dropped.**

- If the host stops sending while armed, the watchdog disarms within the window above and emits `S,TIMEOUT`.
- If the USB cable is pulled while the Nucleo is powered only from USB, the board loses power. Bench-verified per root `README.md:401`: "All four wheels passed a wheels-up USB-pull test at 2 rad/s ... tested at low speed only".
- If the board stays powered but the link dies, the watchdog covers it.
- **Not covered:** a firmware hang. There is no IWDG (`hal_conf.h:58`), and the fault handlers spin forever (`Core/Src/stm32f4xx_it.c:85-92` and following). A fault handler runs above every configurable IRQ, so after a HardFault the TIM6 ISR no longer runs, but TIM3 and TIM4 keep generating the last CCR values with the enables HIGH. See section 16, item 1.

**Field evidence.** `ros2_ws/bench/2026-11-18_hardware_launch/README.md:216-233` records 2 of 9 launches where the watchdog tripped 0.86 s and 2.86 s after arming. A code review there attributed the trips to the Pi bridge's heartbeat. The failure was fail-safe: the latch held.

---

## 9. USART2 and serial protocol reference

### Peripheral configuration

| Item | Value | file:line |
|---|---|---|
| Instance / pins | USART2, PA2 TX, PA3 RX, AF7, push-pull, no pull, very high speed | `Core/Src/stm32f4xx_hal_msp.c:484-489` |
| Baud | 115200 | `Core/Src/main.c:812` |
| Word / parity / stop | 8 bits, none, 1 | `:813-815` |
| Mode / flow control | TX+RX, none | `:816-817` |
| Oversampling | 16 | `:818` |
| `.ioc` | `USART2.VirtualMode=VM_ASYNC` only, so baud and framing are CubeMX defaults | `.ioc:316-317` |
| IRQ | `USART2_IRQn` priority 0/0 -> `HAL_UART_IRQHandler` | `stm32f4xx_hal_msp.c:492-493`, `stm32f4xx_it.c:205-210` |
| RX method | Per-byte interrupt. `HAL_UART_Receive_IT(&huart2, &rx_byte, 1)` is armed at boot (`main.c:316`) and re-armed in `HAL_UART_RxCpltCallback` (`:1119`) and `HAL_UART_ErrorCallback` (`:1129`). No DMA, no idle-line detection. | |
| RX buffers | 1-byte landing slot `rx_byte` (`:142`); 128-byte ring holding up to 127 bytes, one slot kept empty (`:148-151`, `:1111-1112`); 64-byte line buffer holding up to 63 characters (`:1246`, `:1273`) | |
| RX overflow | A byte that arrives while the ring is full is dropped (`:1117`). A line longer than 63 characters is discarded and the parser resyncs on the next `\n` (`:1277-1280`). | |
| TX method | `HAL_UART_Transmit(..., HAL_MAX_DELAY)`, blocking polled, from the main loop only (`:349`, `:359`, `:375`, `:1188`, `:1238`). Nothing transmits from an ISR. | |

**Baud error from quantisation.** USARTDIV = 45,000,000 / (16 x 115200) = 24.414. That gives mantissa 24 and fraction round(0.414 x 16) = 7, so BRR = 0x187. Actual rate = 45 MHz / (16 x 24.4375) = **115089.5 Bd, -0.096%**. The HAL's own integer formula gives the same divisor. The HSI offset comes on top of this (section 2): net about +1.2%.

**Blocking cost.** One byte is 10 bits / 115200 = 86.8 us. A 34-byte line takes 2.95 ms. V+D per tick is 68 bytes = 5.90 ms, which is 29.5% of each 20 ms period and 29.5% of the link (3400 B/s out of 11520 B/s). With a 10 Hz `A` echo the link load is 32.5%. One worst-case main-loop pass (V + D + one `A` + an 11-byte `S`) is 113 bytes = 9.8 ms.

**Partial or failed TX.** The return values of `HAL_UART_Transmit` and `HAL_UART_Receive_IT` are never checked (section 16).

### Host -> board

Line framing (`process_rx`, `:1244-1282`):

- `\n` ends a line. `\r` is ignored anywhere.
- Dispatch is on the first character: `E` goes to `parse_enable`, `K` or `I` to `parse_gain`, anything else to `parse_command` (`:1259-1264`).
- Matching is case-sensitive.

| Message | Format | Fields, units, range | Preconditions | Reply | Malformed or out-of-range input |
|---|---|---|---|---|---|
| Arm | `E,1` | none | none | `S,ARMED` | `s[1] != ','` is ignored. A third character other than `0` or `1` is ignored. **Trailing characters are not checked**: `E,1xyz` arms (`:1196-1198`). |
| Disarm | `E,0` | none | none | `S,DISARMED` | as above |
| Targets | `C,<fl>,<fr>,<rl>,<rr>` | four floats in rad/s, forward positive, each within +/-42.0 | none. Accepted and acked while disarmed. | `A,%+7.2f,%+7.2f,%+7.2f,%+7.2f` (34 bytes, `:1185-1188`) | Wrong tag, a missing number or a missing comma drops the line silently (`:1139-1158`). Any value that is non-finite or has magnitude above 42 rejects the whole line silently and does not feed the watchdog (`:1165-1169`). **Trailing characters after the 4th number are not checked.** `strtof` also accepts leading spaces and hex-float syntax. |
| Kp | `K,<kp>` | float, 0 to 80.0 | disarmed only (`:1215`) | `A,K,%.2f` (`:1236`) | Silent rejection when: no digits, trailing characters (`*end != '\0'`), non-finite, negative, above 80, or armed (`:1225-1228`). |
| Ki | `I,<ki>` | float, 0 to 400.0 | disarmed only | `A,I,%.2f` | same, limit 400 |
| (anything else) | | | | none | dropped by `parse_command`'s tag check |

There is **no** command to query the armed state or the current gains, no reset or version command, and no checksum.

### Board -> host

| Message | Format | Fields, units | Rate or trigger | file:line |
|---|---|---|---|---|
| Velocity | `V,%+7.2f,%+7.2f,%+7.2f,%+7.2f\n` | measured FL, FR, RL, RR in rad/s, forward positive, 2 decimals | every TIM6 tick (50 Hz nominal), armed or not. Dropped if the main loop misses a whole tick (`tx_ready` is a flag, not a counter). | `:327-350` |
| Integral | `D,%+7.2f,%+7.2f,%+7.2f,%+7.2f\n` | integrators in duty counts, within +/-60 | immediately after each `V`, same snapshot | `:354-360` |
| Target ack | `A,%+7.2f,...` | echo of the accepted targets in rad/s | each valid `C` | `:1184-1188` |
| Gain ack | `A,K,%.2f` / `A,I,%.2f` | accepted gain | each valid `K` or `I` | `:1235-1238` |
| Status | `S,ARMED` / `S,DISARMED` / `S,TIMEOUT` | | on the event, sent from the main loop. A single-slot mailbox, so events can be overwritten (section 16). | `:368-376` |

The V/D/A field width `%+7.2f` gives 34-byte lines in normal operation. The largest possible V line (a 32-bit delta glitch) is 58 bytes, which still fits the 64-byte buffer (section 16, item 12).

### Example exchange from boot (`>` host, `<` board)

```
< V,  +0.00,  +0.00,  +0.00,  +0.00      (streams from boot, 50 Hz)
< D,  +0.00,  +0.00,  +0.00,  +0.00
> E,0
< S,DISARMED
> K,10
< A,K,10.00
> I,100
< A,I,100.00
> E,1
< S,ARMED                                 (LD2 on, enables HIGH)
> C,4.00,4.00,4.00,4.00                   (repeat at least every 300 ms; tools use 100 ms)
< A,  +4.00,  +4.00,  +4.00,  +4.00
< V,  +3.69,  +3.35,  +3.69,  +3.35
< D,  +7.37,  +7.70,  +7.37,  +7.70
  ... 50 V/D pairs per second, one A per C ...
> E,0
< S,DISARMED                              (LD2 off, PWM 0, enables LOW)
```

Speed values are multiples of 0.335 rad/s (11 counts = 3.69, 10 counts = 3.35). The integral values are only illustrative.

---

## 10. GPIO table

| Pin | Mode | AF | Pull | Speed | Label | Purpose | file:line |
|---|---|---|---|---|---|---|---|
| PA0 | AF PP | AF2 TIM5_CH1 | none | low | | RL encoder A | `stm32f4xx_hal_msp.c:162-167` |
| PA1 | AF PP | AF2 TIM5_CH2 | none | low | | RL encoder B | same |
| PA2 | AF PP | AF7 USART2_TX | none | very high | `USART_TX` | Host link TX | `stm32f4xx_hal_msp.c:484-489`, `main.h:72` |
| PA3 | AF PP | AF7 USART2_RX | none | very high | `USART_RX` | Host link RX | same, `main.h:74` |
| PA5 | Output PP, init LOW | | none | low | `LD2` | Armed indicator | `main.c:852`, `:870-874` |
| PA6 | AF PP | AF2 TIM3_CH1 | none | low | | FL RPWM | `stm32f4xx_hal_msp.c:275-280` |
| PA7 | AF PP | AF2 TIM3_CH2 | none | low | | FL LPWM | same |
| PA8 | AF PP | AF1 TIM1_CH1 | none | low | | FL encoder A | `stm32f4xx_hal_msp.c:106-111` |
| PA9 | AF PP | AF1 TIM1_CH2 | none | low | | FL encoder B | same |
| PA13 | SWDIO (reset default) | | | | `TMS` | SWD | `.ioc:80-84`, `main.h:82` |
| PA14 | SWCLK (reset default) | | | | `TCK` | SWD | `.ioc:85-89`, `main.h:84` |
| PA15 | AF PP | AF1 TIM2_CH1 | none | low | | RR encoder A | `stm32f4xx_hal_msp.c:131-136` |
| PB0 | AF PP | AF2 TIM3_CH3 | none | low | | FR RPWM | `stm32f4xx_hal_msp.c:282-287` |
| PB1 | AF PP | AF2 TIM3_CH4 | none | low | | FR LPWM | same |
| PB3 | AF PP | AF1 TIM2_CH2 | none | low | | RR encoder B | `stm32f4xx_hal_msp.c:138-143` |
| PB6 | AF PP | AF2 TIM4_CH1 | none | low | | RL RPWM | `stm32f4xx_hal_msp.c:306-311` |
| PB7 | AF PP | AF2 TIM4_CH2 | none | low | | RL LPWM | same |
| PB8 | AF PP | AF2 TIM4_CH3 | none | low | | RR RPWM | same |
| PB9 | AF PP | AF2 TIM4_CH4 | none | low | | RR LPWM | same |
| PC0 | Output PP, init LOW | | none | low | `M1_REN` | FL enable R | `main.c:848-849`, `:862-867` |
| PC1 | Output PP, init LOW | | none | low | `M1_LEN` | FL enable L | same |
| PC2 | Output PP, init LOW | | none | low | `M2_REN` | FR enable R | same |
| PC3 | Output PP, init LOW | | none | low | `M2_LEN` | FR enable L | same |
| PC6 | AF PP | AF3 TIM8_CH1 | none | low | | FR encoder A | `stm32f4xx_hal_msp.c:186-191` |
| PC7 | AF PP | AF3 TIM8_CH2 | none | low | | FR encoder B | same |
| PC8 | Output PP, init LOW | | none | low | `M3_REN` | RL enable R | `main.c:862-867` |
| PC9 | Output PP, init LOW | | none | low | `M3_LEN` | RL enable L | same |
| PC10 | Output PP, init LOW | | none | low | `M4_REN` | RR enable R | same |
| PC11 | Output PP, init LOW | | none | low | `M4_LEN` | RR enable L | same |
| PC13 | Input, EXTI falling | | none | | `B1` | Blue button. The EXTI line is armed, but there is no NVIC enable and no handler. | `main.c:855-858` |
| PC14 / PC15 | reset default (OSC32) | | | | | LSE pins reserved, unused | `.ioc:137-140` |
| PH0 / PH1 | reset default (OSC) | | | | | HSE pins reserved, unused | `.ioc:166-169` |

Port clocks: GPIOC, H, A and B are enabled in `MX_GPIO_Init` (`main.c:842-845`) and re-enabled in the MSP functions (harmless).

### Pin roles changed since the previous report

| Pin | Before (6109762) | Now | Cost |
|---|---|---|---|
| **PB3** | `SYS_JTDO-SWO`, label `SWO` (old `.ioc`) | TIM2_CH2, RR encoder B | **SWO trace is gone.** No ITM/SWV printf and no SWV data trace while the encoder owns the pin. Debugging is SWD only (PA13/PA14). |
| PA15 | unconfigured (JTDI at reset) | TIM2_CH1, RR encoder A | Full JTAG is no longer possible. SWD is unaffected. |
| PA2 / PA3 | AF7 pins set in `MX_GPIO_Init`, but USART2 was dead | Configured by `HAL_UART_MspInit`, USART2 live | none |
| PA5 (LD2) | LOW, never used | armed indicator | none |
| PC0 to PC11 enables | set HIGH once at boot, permanently | LOW at boot, switched by arm/disarm | none (a safety gain) |
| PA0, PA1, PA8, PA9, PC6, PC7 | unconfigured | encoder inputs | PA0 can no longer serve as WKUP for standby wake-up. PA9 is no longer available for USART1_TX. |

---

## 11. Interrupts and NVIC

Priority grouping is `NVIC_PRIORITYGROUP_0` (`stm32f4xx_hal_msp.c:75`, `.ioc:72`): 0 preemption bits and 4 sub-priority bits. **No interrupt can preempt another.** Same-level ties are broken by sub-priority, then by IRQ number.

| IRQ | Preempt / sub | Handler | HAL callback reached | What runs inside |
|---|---|---|---|---|
| SysTick | 0 / 0 (`TICK_INT_PRIORITY 0U`, `hal_conf.h:151`; `.ioc:74`) | `SysTick_Handler` (`stm32f4xx_it.c:184`) | none | `HAL_IncTick()` |
| TIM6_DAC_IRQn | 0 / 0 (`stm32f4xx_hal_msp.c:249`) | `TIM6_DAC_IRQHandler` (`stm32f4xx_it.c:219`) -> `HAL_TIM_IRQHandler(&htim6)` | `HAL_TIM_PeriodElapsedCallback` (`main.c:1059`) | 4 register reads, about 8 float multiplies/divides for velocity, the watchdog check, 4 x `wheel_duty` (float), 4 x `motor_set`, and possibly `motors_disarm`. No string formatting and no blocking calls. |
| USART2_IRQn | 0 / 0 (`stm32f4xx_hal_msp.c:492`) | `USART2_IRQHandler` (`stm32f4xx_it.c:205`) -> `HAL_UART_IRQHandler(&huart2)` | `HAL_UART_RxCpltCallback` (`main.c:1107`), `HAL_UART_ErrorCallback` (`:1125`) | Store one byte in the ring, re-arm a 1-byte receive. On error: re-arm. |
| Cortex faults | 0 / 0 | `NMI_Handler`, `HardFault_Handler`, `MemManage_Handler`, `BusFault_Handler`, `UsageFault_Handler` (`stm32f4xx_it.c:70`, `:85`, `:100`, `:115`, `:130`) | none | infinite loop |
| SVC, DebugMon, PendSV | 0 / 0 | empty (`:145`, `:158`, `:171`) | none | nothing |

**Absent (checked):** `EXTI15_10_IRQHandler` is not defined in `Core/`. It is only a weak alias to `Default_Handler` in `Core/Startup/startup_stm32f446retx.s:402-403`, and its NVIC line is never enabled. `HAL_GPIO_EXTI_Callback` is not defined. There are no TIM1/2/3/4/5/8 IRQs and no DMA IRQs.

### Heavy work in interrupt context

There is none of the dangerous kind:

- `snprintf` and every `HAL_UART_Transmit` run in the main loop only.
- The TIM6 ISR does a few dozen single-precision float operations, and the F4 has an FPU (enabled in `system_stm32f4xx.c:170-172`). Its run time was not measured and is not determinable from source.
- Because nothing preempts, a long TIM6 ISR would delay the USART2 RX interrupt. This UART has no RX FIFO (comment at `main.c:1105-1106`), so the next byte must be read within about one byte time (86.8 us). The current ISR should be far shorter than that, but this has not been measured.

### Variables shared between ISR and main loop

| Variable | Writer(s) | Reader(s) | volatile | Hand-off |
|---|---|---|---|---|
| `vel_fl..rr` (`:125-128`) | TIM6 | main (V line) | yes | Main copies all eight values into locals right after it sees `tx_ready`. This is not atomic as a group: a tick landing mid-copy could mix ticks, but that only happens if the main loop is about 20 ms late. |
| `integ_fl..rr` (`:176-179`) | TIM6, main (`motors_disarm`) | main (D line) | yes | Aligned 32-bit stores are atomic. Disarm is safe because `armed = 0` is written first (`:909-911`). |
| `tx_ready` (`:135`) | TIM6 sets, main clears | main | yes | Byte flag, cleared before sending (`:329`). A missed tick is silently lost. |
| `target_fl..rr` (`:157-160`) | main (`parse_command`, `motors_disarm`), TIM6 (`motors_disarm` on timeout) | TIM6 | yes | All four plus `last_cmd_ms` are written with PRIMASK masked (`:1174-1181`). The clear in `motors_disarm` is not masked, but `armed` is already 0 by then. |
| `last_cmd_ms` (`:183`) | main | TIM6 | yes | Written under PRIMASK in `parse_command`. In `motors_arm` it is written before `armed = 1` (`:931-932`). |
| `motors_armed` (`:202`) | main (arm/disarm), TIM6 (disarm) | both | yes | Byte. Only main can set it to 1. `parse_gain` relies on this (`:1207-1209`). |
| `kp`, `ki` (`:166`, `:171`) | main | TIM6 | yes | Aligned 32-bit store. Written only while disarmed. |
| `status_event` (`:192`) | TIM6 (TIMEOUT), main (ARMED/DISARMED) | main | yes | **Read-then-clear is not atomic** (`:370-371`): a TIMEOUT written between those two lines is lost. A main-loop write can also overwrite a pending TIMEOUT. |
| `rx_ring`, `rx_head` (`:149-150`) | USART2 ISR | main | yes | Single producer and single consumer. 16-bit indices are atomic. |
| `rx_tail` (`:151`) | main | USART2 ISR | yes | same |
| `rx_byte` (`:142`) | HAL in ISR | ISR | no | ISR-only, fine |
| `enc_*`, `enc_*_prev` (`:111-122`) | TIM6 | TIM6 (debugger) | yes | ISR-only in practice |

Also: `motors_disarm()` can run from both contexts. The main-loop call can be interrupted by TIM6, but TIM6 calls it only when `armed` is 1, and the main-loop call clears `armed` as its first statement. Re-entry leaves the same end state.

---

## 12. main() flow

Init order (`Core/Src/main.c:265-316`):

1. `HAL_Init()` (`:265`).
2. `SystemClock_Config()` (`:272`).
3. `MX_GPIO_Init()`: enables LOW, LD2 LOW, B1 EXTI input (`:279`).
4. `MX_TIM3_Init`, `MX_TIM4_Init`, `MX_TIM1_Init`, `MX_TIM2_Init`, `MX_TIM5_Init`, `MX_TIM8_Init`, `MX_TIM6_Init`, `MX_USART2_UART_Init` (`:280-287`).
5. Start the 8 PWM channels at 0% (`:290-297`).
6. Start the 4 encoders (`:304-307`).
7. Start TIM6 with its interrupt (`:312`). From here, ticks and telemetry begin.
8. Arm the first 1-byte UART receive (`:316`).
9. No arming, no delay, no banner message.

Any `Error_Handler()` during init disables interrupts and spins (`:1291-1300`). That happens before the enables go HIGH, so it is safe at init.

The `while(1)` loop (`:323-381`) has no delays. Each pass:

1. If `tx_ready`: clear it, snapshot velocities and integrals, send `V` then `D` (blocking) (`:327-361`).
2. `process_rx()`: drain the ring, assemble lines, dispatch `E`/`K`/`I`/`C`, which may send `A,...` (blocking) (`:365`).
3. If `status_event` is set: send one `S,...` line (blocking) and clear it (`:368-376`).

The loop no longer contains the old hard-coded drive demo.

Stack and heap: `_Min_Heap_Size = 0x200` (512 B) and `_Min_Stack_Size = 0x400` (1024 B) (`STM32F446RETX_FLASH.ld:41-42`), matching `.ioc:185` and `:197`. RAM is 128 KB and FLASH 512 KB (`:47-48`). `_sbrk` refuses to grow the heap into the reserved stack (`sysmem.c:53-79`). The largest stack users are 64-byte buffers in the main loop and in `parse_command`, the static 64-byte line buffer, and newlib's `snprintf`. Real stack use was not measured.

---

## 13. Constants and tunables

| Name | Value | Unit | file:line | What changing it affects |
|---|---|---|---|---|
| `COUNTS_PER_REV` | 937.2 | counts per wheel rev | `main.c:38` | Velocity scale for all wheels. It must match the encoder PPR x 4 x gear ratio. |
| `TICK_SECONDS` | 0.02 | s | `main.c:40` | Velocity scale and integral rate. It must match TIM6 (PSC 8999 / ARR 199); nothing enforces that. |
| `TWO_PI` | 6.283185 | rad | `main.c:41` | Velocity scale (truncation is negligible) |
| `DUTY_CEILING` | 300 | counts of 1000 | `main.c:48` | Top speed (feedforward alone saturates at 300 / 23.85 = 12.58 rad/s) and the PWM safety cap |
| `DUTY_PER_RAD_S` | 23.85 | counts per rad/s | `main.c:52` | Feedforward. This is the open-loop behaviour at Kp = Ki = 0. |
| `MAX_CMD_RAD_S` | 42.0 | rad/s | `main.c:56` | Reject threshold for `C` (reject, not clamp) |
| `KP_MAX` | 80.0 | counts per rad/s | `main.c:63` | Reject threshold for `K` |
| `KI_MAX` | 400.0 | counts per (rad/s x s) | `main.c:68` | Reject threshold for `I` |
| `I_LIMIT` | 60.0 | counts | `main.c:75` | Windup bound and how much friction the integral can cover |
| `DIR_FL/FR/RL/RR` | -1 / +1 / -1 / +1 | sign | `main.c:82-85` | Encoder sign per wheel. A wrong sign turns that wheel's feedback positive. |
| `RX_RING_SIZE` | 128 | bytes (power of 2) | `main.c:148` | RX burst tolerance (127 bytes is about 11 ms of continuous input) |
| `CMD_TIMEOUT_MS` | 300 | ms | `main.c:188` | Watchdog window. The host heartbeat must be well inside it. |
| `STATUS_ARMED/DISARMED/TIMEOUT` | 1 / 2 / 3 | enum | `main.c:193-195` | Status mailbox codes |
| `line[]` | 64 | bytes | `main.c:1246` | Longest accepted command line (63 characters) |
| `char buf[64]` / `[24]` | 64, 24 | bytes | `main.c:343`, `:1184`, `:1235` | Telemetry and ack formatting |
| `kp`, `ki` initial values | 0.0, 0.0 | | `main.c:166`, `:171` | Boot behaviour (open loop) |
| TIM3/TIM4 PSC/ARR | 89 / 999 | | `main.c:556-558`, `:617-619` | PWM frequency and duty resolution. Changing ARR also changes the meaning of `DUTY_CEILING` and `DUTY_PER_RAD_S`. |
| TIM6 PSC/ARR | 8999 / 199 | | `main.c:726-728` | Control rate. It must be kept consistent with `TICK_SECONDS`. |
| Encoder IC filter | 15 | | `main.c:467` and others | Glitch rejection versus maximum count rate |
| `TICK_INT_PRIORITY` | 0 | | `hal_conf.h:151` | SysTick priority |
| Heap / stack | 0x200 / 0x400 | bytes | `STM32F446RETX_FLASH.ld:41-42` | Memory reserve |

---

## 14. Resource headroom for upcoming work

**Free timers:** TIM7 (basic) and TIM9 to TIM14. TIM1/2/3/4/5/6/8 are all used.

**DMA:** all streams on DMA1 and DMA2 are free (none used). The HAL DMA module is already compiled (`hal_conf.h:86`).

**UARTs:** USART1, USART3, UART4, UART5 and USART6 are free. USART2 is taken.

**I2C:** I2C1, I2C2, I2C3 and FMPI2C1 are all free. `HAL_I2C_MODULE_ENABLED` is commented out (`hal_conf.h:56`) and would need enabling through CubeMX.

**SPI:** SPI1 to SPI4 are free.

**Pins that are explicitly free** (not in the `.ioc` pin list `.ioc:23-58`):

- PA4, PA10, PA11, PA12
- PB2, PB4, PB5, PB10, PB12, PB13, PB14, PB15
- PC4, PC5, PC12
- PD2

Board-level solder-bridge use of these pins on the Nucleo is not determinable from source.

### Check of the MPU-9250 plan (I2C2, SCL PB10, SDA PC12, both AF4)

| Resource | Status | How checked |
|---|---|---|
| I2C2 peripheral | **Free** | Not in `Mcu.IP*` (`.ioc:9-20`). No handle in `main.c:96-104`. I2C HAL disabled (`hal_conf.h:56`). |
| PB10 | **Free** | Absent from `Mcu.Pin*` (`.ioc:23-58`), `main.h`, and every `HAL_GPIO_Init` call. GPIOB clock already enabled (`main.c:845`). |
| PC12 | **Free** | Same checks. GPIOC clock already enabled (`main.c:842`). Its neighbours PC10 and PC11 are the M4 enables, so take care during wiring only. |
| PB3 | **Conflict if chosen instead.** PB3 is the other common I2C2_SDA option on the F446, and it is now TIM2_CH2 (RR encoder B). | `stm32f4xx_hal_msp.c:138-143` |
| AF numbers | PB10 = I2C2_SCL and PC12 = I2C2_SDA, both AF4. This matches my understanding of the F446 alternate-function table, but **verify it in DS10693 Table 11**. It cannot be confirmed from repo files. | |
| Pull-ups | none configured anywhere. I2C needs them, either on the module or external. Whether the MPU-9250 breakout has them is not determinable from source. | |

**No conflict found in source.** Timing and link-budget consequences of the proposed `M,gx,gy,gz,ax,ay,az` line:

- **Line length.** The worst case is 6 x "-32768": 2 + 36 + 5 + 1 = **44 bytes**.
- **Link load.** V + D + M = 112 bytes per tick, so 112 x 50 = 5600 B/s. That is **48.6%** of the 11520 B/s link, or **51.6%** with a 10 Hz `A` echo.
- **Main-loop blocking.** 112 bytes is **9.7 ms** of blocking TX per tick, or 12.7 ms with one `A`. That is still under the 20 ms tick, but it narrows the margin before `tx_ready` ticks get dropped.
- **I2C read time.** A 14-byte burst read takes roughly 0.41 ms at 400 kHz or 1.64 ms at 100 kHz (about 18 bytes x 9 bits plus framing). A blocking `HAL_I2C_Mem_Read` inside the TIM6 ISR would delay USART2 RX far beyond the 86.8 us byte time, because nothing can preempt it. Do the read in the main loop, or with IT or DMA.
- **Host tools.**
  - `tools/i_check.py:77-79` treats every line that is not `V` or `D` as a reply. Streaming `M` lines would make its exact-match checks (`r == ["A,I,50.00"]`, `:102`) fail.
  - `step_logger.py` ignores unknown prefixes (`:372-415`), so `M` placed between `V` and `D` does not break its V/D pairing.
  - `serial_console.py` and `serial_monitor.py` ignore it.
  - The ROS 2 `nucleo_bridge` parser is out of scope and should be checked.

---

## 15. What changed since the previous report

`git log --oneline 6109762..HEAD -- firmware/stm32/nucleo_f446re/` returns 20 commits (dates from `git log`):

| Commit | Date | Subject | Firmware effect |
|---|---|---|---|
| `b7180a1` | 2026-08-19 | feat: add quadrature encoder mode for all four wheels | TIM1/TIM2/TIM5/TIM8 encoder TI12 with filter 15. `.ioc` and MSP regenerated. PB3 moved from SWO to TIM2_CH2. |
| `8a74282` | 2026-08-20 | feat: read raw encoder counts each loop for bring-up test | `encoders_read_raw()` and the `enc_*` globals |
| `0c474ef` | 2026-08-22 | feat: compute wheel velocities via 50Hz TIM6 interrupt | TIM6 50 Hz, `TIM6_DAC_IRQHandler`, `vel_*` |
| `b69223e` | 2026-08-23 | docs: verify velocity on hardware, note sign convention open item | comments only |
| `a4dc499` | 2026-08-28 | feat: forward-positive per-wheel sign convention for encoder velocities | `DIR_*` constants, signed-width casts |
| `523d856` | 2026-09-01 | feat: disarm-at-boot safety with armed state gate and duty ceiling | `motors_armed`, `motors_disarm`, `DUTY_CEILING`, gate in `motor_set` |
| `9a9e948` | 2026-09-10 | chore: enable USART2 peripheral (115200 8N1, IT RX) for serial link | USART2 in `.ioc`, `MX_USART2_UART_Init`, `HAL_UART_MspInit`, IRQ handler |
| `1aa9e57` | 2026-09-14 | feat: stream measured wheel velocities over USART2 at 50 Hz | `V,...` telemetry and `tx_ready`. Removed the demo loop. Added `serial_monitor.py`. |
| `55741f4` | 2026-09-16 | feat: receive and parse wheel-velocity commands over USART2 | RX ring, `process_rx`, `parse_command`, `A,...`, error-callback re-arm. Added `serial_console.py`. |
| `675de92` | 2026-09-21 | feat: add command watchdog with explicit arm and latching disarm | `E,1`/`E,0`, `motors_arm`, watchdog, `S,...`, LD2 indicator, enables switched |
| `87d9f68` | 2026-09-21 | chore: suppress duplicate heartbeat acks in serial console | tools only |
| `018e792` | 2026-10-01 | feat: open-loop wheel drive from validated serial commands | targets drive PWM through `DUTY_PER_RAD_S`. `MAX_CMD_RAD_S` rejection. |
| `c68333f` | 2026-10-01 | feat: tighten command watchdog to 300 ms | `CMD_TIMEOUT_MS` changed to 300 |
| `3c0b9ff` | 2026-10-12 | feat: P-only closed-loop wheel velocity control with live K gain | `kp`, `K,` command, `KP_MAX` |
| `4969c64` | 2026-10-13 | feat: step-response logger and plotter for wheel velocity tuning | tools only |
| `946ab19` | 2026-10-13 | docs: Step 6 piece 2 P-control bench results (2026-10-12) | docs and data |
| `3807ac1` | 2026-10-13 | docs: correct bench README details and update main README for P control | docs |
| `47b3292` | 2026-10-20 | feat(firmware): PI wheel velocity control with integral clamp and D telemetry | `ki`, `I,` command, `I_LIMIT`, `integ_*`, `D,...` line, shared `parse_gain` |
| `70b130b` | 2026-10-20 | feat(tools): Ki and integral telemetry in logger and plotter, add i_check | tools only |
| `e561932` | 2026-10-20 | docs: PI control bench results (2026-10-19) | docs and data |

The commits that introduced specific behaviours were confirmed with `git log -S`: the LD2 set in `675de92`, the enable LOW on disarm in `523d856`, `HAL_UART_ErrorCallback` in `55741f4`, and removal of the `mecanum_drive(500,...)` demo in `1aa9e57`.

### Items from section 7 of the old report

| # | Old item | Status | Note |
|---|---|---|---|
| 1 | USART2 pins wired but peripheral dead | **Resolved** (`9a9e948`) | USART2 is live: `main.c:801-827`, `stm32f4xx_hal_msp.c:468-500`, `stm32f4xx_it.c:205-210`. |
| 2 | B1 interrupt armed but unreachable | **Still open** | `main.c:855-858` still sets IT_FALLING. There is still no NVIC enable, no `EXTI15_10_IRQHandler` and no callback. Harmless but misleading. |
| 3 | `main()` loop is a fixed demo | **Resolved** (`1aa9e57`, `018e792`) | The loop now does telemetry, RX and status (`main.c:323-381`). `mecanum_drive()` survives as dead code (`:967`). |
| 4 | TIM1/2/5/6/7/8 unused | **Changed** (`b7180a1`, `0c474ef`) | TIM1/2/5/8 are encoders and TIM6 is the tick. Only TIM7 of that list remains free. |
| 5 | LD2 configured but unused | **Resolved** (`675de92`) | Armed indicator (`main.c:918`, `:933`). |
| 6 | ARR preload disabled; compare preload not explicit | **Still open** (unchanged) | `main.c:560`, `:621`. CCR is now rewritten every 20 ms from the ISR. As stated in section 4, OCxPE is set by the HAL, which cannot be verified from the repo. |
| 7 | Enables set HIGH once, never toggled | **Resolved** (`523d856`, `675de92`) | LOW at boot and on disarm (`main.c:900-902`), HIGH on arm (`:927-929`). |
| 8 | HSE pins reserved, HSI in use, `HSE_VALUE` leftover | **Still open, and now with a measured cost** | Still HSI (`main.c:401-405`). Bench logs show the tick about 1.3% fast (section 2). |
| 9 | Copyright boilerplate | **Still open** (no functional effect) | e.g. `main.c:9` |

---

## 16. Known issues, TODOs and inconsistencies (current)

No `TODO`, `FIXME`, `XXX` or `HACK` comment exists in `Core/` (checked with grep). The items below are ranked by how much they matter on the real robot.

1. **No hardware watchdog: a firmware hang leaves the motors running.** The command watchdog lives in the TIM6 ISR. The fault handlers loop forever (`stm32f4xx_it.c:85-92` and the others), and IWDG is not enabled (`hal_conf.h:58`). A runtime HardFault, or any lock-up that stops TIM6, leaves TIM3/TIM4 producing the last CCR values with the enables HIGH. The wheel would run at up to 30% duty until power is removed. Mitigations would be an IWDG, or fault handlers that zero the CCRs and drop the enables. Not observed on the bench.
2. **Commands above about 12.6 rad/s are accepted but cannot be reached.** `MAX_CMD_RAD_S` is 42 (`main.c:56`), but the duty ceiling of 300 caps the speed. Feedforward alone saturates at 300 / 23.85 = 12.58 rad/s, and the bench measured 12.1 to 12.7 rad/s at the ceiling (`bench/2026-10-19_pi_control/README.md:177-178`). Above that the integrator pegs at +60 and nothing reports saturation to the host. On a mecanum base, one saturated wheel distorts the commanded motion vector. The Pi kinematics should know the real limit.
3. **HSI clock about 1.3% fast** (section 2). Speeds, the tick rate, the watchdog window and the baud rate are all off by about 1.2 to 1.3%. Real wheel speed is 1.3% above the command, which may bias odometry depending on how the Pi integrates (out of scope). It is parked as a known issue (`ros2_ws/bench/2026-11-01_nucleo_bridge/README.md:213-215`).
4. **Intermittent watchdog trips in the field.** 2 of 9 launches tripped (`ros2_ws/bench/2026-11-18_hardware_launch/README.md:216-233`). They were attributed to the Pi bridge and were fail-safe. Firmware observations relevant to the investigation:
   - (a) `C` lines are acked while disarmed (`main.c:1137-1189` has no armed check). An `A,...` therefore does not show that the board is armed.
   - (b) There is no command to query the armed state.
   - (c) `S,TIMEOUT` can be lost (item 6).
5. **Blocking TX in the main loop.** Every reply uses `HAL_MAX_DELAY` polling. The worst case is about 9.8 ms per pass today, and about 12.7 ms with the planned `M` line. If one pass ever exceeds 20 ms (for example several queued `C` lines each producing a 2.95 ms ack), a `V`/`D` sample is silently dropped (`tx_ready` is a flag, not a counter, `main.c:135`). Possible fixes are interrupt or DMA TX with a queue.
6. **The status mailbox can lose events.** `status_event` is a single slot (`main.c:192`). The read and clear at `:370-371` are not atomic against the TIM6 write at `:1093`. A main-loop `E,...` in the same `process_rx` pass also overwrites a pending TIMEOUT (`:1197-1198`). The host could miss `S,TIMEOUT` and never learn why its commands stopped working.
7. **RX chain has no recovery if re-arming fails.** The return value of `HAL_UART_Receive_IT` is not checked (`main.c:316`, `:1119`, `:1129`). If a re-arm is ever refused (for example with HAL_BUSY because of HAL locking against a concurrent `HAL_UART_Transmit`), reception stops permanently and only a reset restores it. The fail-safe consequence is a watchdog trip and no way to re-arm. Whether this F4 HAL version (FW_F4 V1.28.3, `.ioc:181`) locks the handle in `HAL_UART_Transmit` is **not determinable from source**, because `Drivers/` is not tracked. Hours of bench running suggest it does not happen in practice.
8. **`E,1` while armed silently re-arms.** It zeroes targets and integrals and pulses the enables LOW (`main.c:922-934`), so the robot stops until the next `C`. It also emits a second `S,ARMED`.
9. **Inconsistent strictness in parsing.** `K`/`I` reject trailing characters (`main.c:1225`). `C` and `E` do not (`:1146-1158`, `:1196-1198`): `E,1junk` arms and `C,1,2,3,4junk` is accepted.
10. **Build not reproducible from the repo.** `Drivers/`, `.project`, `.cproject` and `.mxproject` are git-ignored (`.gitignore:84-88`, `:141`). The V/D/A lines use `%f` in `snprintf` (`main.c:344-346`, `:1185`, `:1236`). With newlib-nano that needs the linker option `-u _printf_float`, which would live in the untracked `.cproject`: not determinable from source. The bench logs show floats printing, so the local project has it.
11. **Stale or misleading comments.**
    - `main.c:109-110` says the encoder counts are "updated each loop". They are updated in the TIM6 ISR (`:1063`).
    - `main.c:51` says "the PID corrects", but the controller is PI.
    - The `D,...` line holds integrals, not a derivative.
    - `motor_set()`'s enable-pin parameters are unused (`:936-938`).
    - The old report described PA2/PA3 as configured in `MX_GPIO_Init`. They are now configured in `HAL_UART_MspInit`.
12. **`snprintf` length not clamped before transmit** (`main.c:347-349`, `:1187-1188`, `:1237-1238`). If the output were ever truncated, `n` would exceed the buffer and `HAL_UART_Transmit` would read past it. By the arithmetic in section 9, the worst case is 58 bytes against a 64-byte buffer, so it is safe today. Widening the format or adding fields could break it.
13. **Dead code: `mecanum_drive()`** (`main.c:967-978`). It is unused. If someone revives it, its `int16_t` mixer bypasses `wheel_duty()`'s float pre-clamp and could overflow for large inputs.
14. **B1 EXTI armed with no handler** (`main.c:855-858`, old item 2). Harmless while the NVIC line stays disabled.
15. **`.ioc` versus code details.**
    - `ProjectManager.functionlistsort` (`.ioc:203`) lists the init functions only up to `MX_TIM6_Init` and omits `MX_USART2_UART_Init`. The generated code calls it last anyway (`main.c:287`). Worth a check on the next regeneration.
    - `HSE_VALUE` and the PH0/PH1 HSE pins are leftovers (section 2).
    - `NVIC.ForceEnableDMAVector=true` is set with no DMA in use (`.ioc:67`).
    - Otherwise every timer, USART and clock value in the `.ioc` matches the code.
16. **Encoder inputs have no internal pull-ups** (`stm32f4xx_hal_msp.c:108`, `:133`, `:140`, `:164`, `:188`). Whether external pull-ups exist is not determinable from source. The bench shows clean counting.
17. **Quantisation** is 0.335 rad/s per count at 50 Hz (section 6). It limits low-speed resolution and drives the audible P-term chatter noted in `bench/2026-10-12_p_control/README.md:146-149`.
18. **Auto-reload preload disabled on the PWM timers** (old item 6). There is no practical effect while ARR is constant.
19. **FR once-per-revolution drag** is mechanical, not firmware (`bench/2026-10-19_pi_control/README.md:204-228`). It is listed because it shows up in the `D` telemetry.

---

## 17. Host tools (brief)

| Script | What it does | Sends | Parses |
|---|---|---|---|
| `tools/serial_monitor.py` | Pretty-prints wheel speeds | nothing | `V,` lines with 5 fields. Everything else is ignored. |
| `tools/serial_console.py` | Interactive console with a 100 ms heartbeat thread that resends the last `C` | `E,1`, `E,0`, `C,%.2f x4` | `S,` and `A,` (duplicate acks suppressed), and `V,` (printed when non-zero). `D,` is ignored. |
| `tools/step_logger.py` | One-wheel step response to CSV. Sequence: E,0 handshake (retried once), K and I with required acks, E,1, phased `C` at 100 ms, no-motion check, E,0 in `finally`. | `E,0`, `K,%g`, `I,%g`, `E,1`, `C,%.2f x4` | `S,DISARMED`/`S,ARMED`, `A,K,`/`A,I,`, the velocity `A,`, `V,` and `D,` pairing. Any `S,` mid-run aborts. |
| `tools/plot_step.py` | Offline: reads logger CSVs, prints the mean/error/jitter/over/t63/t_in/I_ss/gaps table, and plots speed and integral | nothing (no serial port) | CSV files only |
| `tools/i_check.py` | USB-only protocol self-test, 13 checks | `E,0`, `I,50`, `I,500`, `I,-1`, `I,abc`, `K,10`, `E,1` with a `C,0,0,0,0` heartbeat, `I,50` while armed, `E,0`, `I,0` | `S,`, `A,I,`/`A,K,`, V/D counts and pairing, all-zero `D` |

All the serial tools auto-detect `/dev/cu.usbmodem*` (macOS naming) and use 115200 8N1.

---

## Appendix: signal map per wheel

| Wheel | Motor | PWM timer | RPWM (fwd) | LPWM (rev) | Enable pins | Encoder timer | Encoder A | Encoder B | DIR | Counter |
|---|---|---|---|---|---|---|---|---|---|---|
| FL | M1 | TIM3 (1 kHz) | CH1 PA6 | CH2 PA7 | PC0 (REN), PC1 (LEN) | TIM1 (APB2) | PA8 AF1 | PA9 AF1 | -1 | 16-bit |
| FR | M2 | TIM3 (1 kHz) | CH3 PB0 | CH4 PB1 | PC2 (REN), PC3 (LEN) | TIM8 (APB2) | PC6 AF3 | PC7 AF3 | +1 | 16-bit |
| RL | M3 | TIM4 (1 kHz) | CH1 PB6 | CH2 PB7 | PC8 (REN), PC9 (LEN) | TIM5 (APB1) | PA0 AF2 | PA1 AF2 | -1 | 32-bit |
| RR | M4 | TIM4 (1 kHz) | CH3 PB8 | CH4 PB9 | PC10 (REN), PC11 (LEN) | TIM2 (APB1) | PA15 AF1 | PB3 AF1 | +1 | 32-bit |
