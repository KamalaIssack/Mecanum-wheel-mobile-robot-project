# Session 8D: the IMU on ROS 2, checked on the robot (2026-12-22)

This bench session tested the whole IMU path on the real robot for the first
time: the chip, the Nucleo firmware that sends its readings, and
`nucleo_bridge` on the Raspberry Pi, which publishes them as
`/imu/data_raw`. The questions were simple ones. Does the data arrive at the
right rate, is it close to zero when the robot stands still, does a left turn
read as positive, and does the robot model place the IMU the right way
round? Result: every check passed. 50.6 messages per second with none lost,
a heading drift of 0.4° per minute at rest, and 91.5° measured for a turn of
about 90°. One problem came up that matters later: the Nucleo's command
watchdog tripped once when a new ROS 2 node joined during the run.

Code: [`main.c`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c)
(the `M` line), [`nucleo_bridge.py`](../../src/mecanum_control/mecanum_control/nucleo_bridge.py).
Commits:
[071e67e](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/071e67e)
(firmware sends the `M` line),
[86e6efe](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/86e6efe)
(`nucleo_bridge` publishes `/imu/data_raw`) and
[be75d27](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/be75d27)
(this session's data).

## Background: from counts to rad/s

The IMU is one chip fixed to the robot's body. It measures how the whole
robot turns and accelerates; the wheels are measured separately, by the
encoders. On every 50 Hz tick the Nucleo sends the raw numbers:

```
M,-178,-21,13,210,204,9150
  gx   gy  gz ax  ay  az
```

`gx`, `gy`, `gz` are the turning speeds about the robot's X (forward), Y
(left) and Z (up) axes. Only `gz`, the yaw rate, is used by the EKF. `ax`,
`ay`, `az` are the accelerations along the same axes.

The numbers are counts. The gyro range is ±500 °/s over ±32768 counts, so
65.5 counts are 1 °/s. The accelerometer range is ±4 g, so 8192 counts are
1 g. The bridge converts them to rad/s and m/s².

A gyro at rest does not read exactly zero. That constant error is its
**bias**. The bridge averages the first 100 `M` lines (2 s) after start-up,
before it arms the board, and subtracts that average from every reading.
The robot must stand still during those 2 s.

## Setup

- Date: 2026-12-22, on the bench. Clock times are local time (UTC+3).
- **XT60 unplugged**: no motor power. The board was armed (LD2 on), but
  nothing could move.
- Host: Raspberry Pi 5, Ubuntu 24.04 LTS, ROS 2 Jazzy, powered from the
  official supply. Nucleo-F446RE on the Pi's USB, `/dev/ttyACM0`,
  115200 8N1.
- Firmware: `main.c` as committed in 071e67e (md5 `8e03b4ce…`), flashed at
  the start of the session.
- Bridge: `feat/imu-bridge` at 86e6efe. `colcon test` on the Pi: 65 tests, 0
  failures, 2 skipped.
- IMU settings: ±500 °/s, ±4 g, 20 Hz low-pass filters on the chip.
- One launch of `hardware.launch.py`, from 13:34:58 to 14:28, covers every
  check below.

## Results

| Check | Expected | Measured | |
|---|---|---|---|
| Rate of `/imu/data_raw` | about 50.6 Hz | 50.63 Hz, longest gap 29.7 ms | ✅ |
| Yaw rate at rest, mean | near 0 | −0.006 °/s (−0.00011 rad/s) | ✅ |
| Yaw rate at rest, noise (σ) | below the 0.01 rad/s guess | 0.00075 rad/s | ✅ |
| Z acceleration at rest | about 10.9 m/s² | 10.93 m/s² | ✅ |
| Sign: left turn | positive `gz` | positive | ✅ |
| Size: about 90° by hand | about 90° | 91.5° | ✅ |
| `base_link` to `imu_link` | (−0.046, 0.005, 0.208) m, no rotation | the same, yaw 0.000° | ✅ |
| Older serial tool | still reads `V` lines | yes, 1 line rejected at start-up | ✅ |

### Rate and lost messages

The expected rate is 50.6 Hz, not 50, because the Nucleo runs on its
internal clock, which is about 1.3% fast (a known issue, seen on
`/wheel_speeds` as well).

![Time between IMU messages](plots/imu_intervals.png)

Each bar counts how often a given time passed between two messages. Almost
all are 20 ms apart. The few at 10 and 30 ms come from the bridge, which
looks at the serial port every 10 ms and so sometimes sees a line one look
early or late. A lost message would leave about 40 ms, and there is none.
The vertical axis is logarithmic, so that the rare cases are visible.

### Standing still

The robot stood untouched for 59 s
([`data/imu_still`](data/imu_still), 2984 messages).

![Gyro noise at rest](plots/still_gyro_noise.png)

**Top:** every yaw rate reading. The points lie on lines because the chip
sends whole counts, and one count is 0.015 °/s. The grey band is one
standard deviation, σ = 0.043 °/s = 0.00075 rad/s, about 3 counts.

**Bottom:** the heading error those readings add up to. With the bias
removed (green), the heading drifts by only 0.36° in 59 s. The red line is
what the same data would give if the bias, 16.2 counts or 0.25 °/s, were
left in: 14° in the same minute. That difference is the reason for the 2 s
calibration at start-up.

**What this means for the EKF.** σ² is 5.6 × 10⁻⁷ (rad/s)², about 180 times
smaller than the 10⁻⁴ I had guessed for the EKF. I kept 10⁻⁴. The measured
value only covers a robot at rest. Driving adds vibration and scale errors
that this test cannot see, and with 5.6 × 10⁻⁷ the filter would ignore the
wheels almost completely. The measured value is therefore the lower limit,
and the final one comes from the floor-driving sessions.

**Z acceleration.** At rest an accelerometer should read 1 g, 9.81 m/s².
This chip reads 10.93 m/s² (1.115 g), the same offset found on 11 December.
It is published as measured, because the EKF does not use the
accelerometer.

### Turned by hand

I turned the whole robot about 90° left, held it, and turned it back
([`data/imu_turn`](data/imu_turn), 36 s).

![Hand turn](plots/hand_turn.png)

**Top:** the yaw rate. It is positive while turning left and negative on the
way back, which is the sign convention the EKF needs.

**Bottom:** the angle, found by adding up rate × time. The gyro gives 91.5°
for a turn that I judged by eye to be 90°. It ends at −7.7°, not 0, and it
was right: the robot did stand slightly too far to the right afterwards. I
had overshot on the way back.

The dashed line is what `/odom` reports from the wheels. It stays at exactly
0, because the wheels did not roll. The wheels cannot see a turn they do not
roll through, and that is the gap the gyro fills.

### Direction of the IMU in the robot model

![IMU axes in Foxglove](images/foxglove_imu_axes.webp)

Red is X (forward), green is Y (left), blue is Z (up). The arrows of
`imu_link` point the same way as those of `base_link`, at the centre of the
robot. `tf2_echo base_link imu_link` confirms it with numbers: no rotation,
and a position of (−0.046, 0.005, 0.208) m
([`data/tf_base_to_imu.txt`](data/tf_base_to_imu.txt)). This was the first
launch on the Pi with the corrected `imu_yaw` of 0 (fe7b407).

## Challenges and how they were handled

1. **No `M` lines after flashing.** The new firmware ran and sent `V` and
   `D` lines, but no `M` line. The firmware sends one only when the IMU read
   worked, so the Nucleo could not reach the IMU. Unplugging the USB cable
   for 5 s fixed it. The likely cause: flashing resets the Nucleo but not
   the IMU, which stays powered, so a reset in the middle of an I2C read can
   leave the IMU holding the bus. The firmware sets the IMU up only once, at
   boot, so it did not recover by itself. I did not measure the bus, so a
   loose wire is not fully excluded. Rule from now on: power-cycle the board
   after flashing.
2. **The watchdog tripped once, in the middle of the run.** At 14:21:49, 47
   minutes after arming, the bridge logged `Nucleo watchdog fired
   (S,TIMEOUT)` and the board disarmed itself. This was 3.3 s after I had
   started `tf2_echo`, and 0.2 s after a change in the ROS 2 network
   appeared in the log. It fits the known limit in the
   [HB1 write-up](../2026-12-09_bridge_heartbeat/README.md#known-limits-and-open-items):
   when a new node joins, one `publish()` can block the bridge's only
   thread for about 320 ms, longer than the 300 ms watchdog allows. The
   blocked call itself was not measured this time. `ros2 topic hz` and two
   bag recorders joined the same launch without a trip. The recordings are
   not affected, and the failure is safe (motors off), but it has to be
   fixed before the robot drives on the floor.
3. **One rejected line in the serial tool.** `serial_monitor.py` reported
   `malformed: V,  +210,185,9125`. It is the start of a `V` line joined to
   the end of a later `M` line, at the point where old data in the serial
   buffer ended and live data began. It came after the first 11 lines, and
   the 150 that follow are clean. The bridge rejects such lines as well.
4. **Foxglove showed no frames.** It was not connected: the saved layout
   pointed to `localhost` instead of `ws://mecanum-pi.local:8765`.

## Known limits

- The 90° was judged by eye, so the gyro's scale is only checked to within a
  few degrees.
- The robot must stand still for the first 2 s after launch. A slow, steady
  turn in that time would be taken for bias.
- `step_logger.py` and `i_check.py` were not run, because they need motor
  power. From the code, both skip `M` lines.

## Data file index

| File | Contents |
|------|----------|
| `data/launch_console.txt` | Console of the whole launch, including the measured gyro bias, the watchdog trip and the shutdown. |
| `data/imu_hz.txt` | `ros2 topic hz /imu/data_raw`, 20 s. |
| `data/imu_still/` | Bag, 59 s at rest: `/imu/data_raw`, `/wheel_speeds`, `/odom`. |
| `data/imu_still_stats.txt` | Mean, σ and variance of that bag, as printed on the bench. |
| `data/imu_turn/` | Bag, 36 s, the hand turn: the same three topics. |
| `data/imu_turn_angle.txt` | Integrated angle once per second, as printed on the bench. |
| `data/tf_base_to_imu.txt` | `tf2_echo base_link imu_link`. |
| `data/serial_monitor.txt` | 3 s of `serial_monitor.py` on the new firmware. |
| `tools/make_plots.py` | Regenerates the three plots and prints the figures quoted here. No ROS needed. |
| `plots/` | The three plots above. |
| `images/foxglove_imu_axes.webp` | Foxglove 3D view of the frames. |

## Conclusion and next step

The IMU data that reaches ROS 2 is complete, quiet, has the right sign and
sits the right way round in the robot model. Next: give it to the EKF
together with the wheel odometry
([session 8F](../2026-12-22_ekf_push/), the same day). The heartbeat problem
gets its own session before the robot drives under its own power.
