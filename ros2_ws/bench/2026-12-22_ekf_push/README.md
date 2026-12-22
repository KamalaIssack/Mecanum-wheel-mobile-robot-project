# Session 8F: wheels and gyro fused by an EKF, robot pushed by hand (2026-12-22)

The robot now has two sources for its motion: the wheel encoders, which
measure distance well but are fooled when the mecanum rollers slip, and the
IMU's gyro, which measures turning directly. An Extended Kalman Filter
(EKF, from the `robot_localization` package) combines them into one
estimate. This session ran it on the real robot for the first time. The
robot stood on the floor with the motors off, and I pushed it 1 m forward
and back, then turned it 90° left and back.

Result: the EKF followed every motion. In the 90° turn the wheels alone
reported 78.2°, 15° too little, while the EKF reported 92.9°, close to the
turn I made. On distance the EKF and the wheels agreed to within 1.3 mm at
both ends of each push. The recordings also showed that the distance itself reads about 1.3% short,
because of the Nucleo's clock.

Code: [`ekf.yaml`](../../src/mecanum_bringup/config/ekf.yaml),
[`hardware.launch.py`](../../src/mecanum_bringup/launch/hardware.launch.py),
[`mecanum_odometry.py`](../../src/mecanum_control/mecanum_control/mecanum_odometry.py),
[`nucleo_bridge.py`](../../src/mecanum_control/mecanum_control/nucleo_bridge.py).
Commits:
[d66ad1d](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/d66ad1d)
(the EKF and the covariances) and
[62b14e2](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/62b14e2)
(this session's data).

## Background: what the filter does

50 times a second the EKF predicts where the robot should be from its last
speed, then corrects that prediction with each new measurement. How far it
moves towards a measurement depends on how much that measurement is trusted.
The trust is a number sent with each message, the **covariance**: small means
"believe me", large means "I may be wrong".

| Input | Used from it | Variance | Why |
|---|---|---|---|
| `/odom` (wheels) | forward speed vx | 0.0001 (m/s)² | precise when rolling straight |
| | sideways speed vy | 0.0004 (m/s)² | relies on the rollers |
| | yaw rate | 0.0025 (rad/s)² | turning slips the most |
| `/imu/data_raw` (gyro) | yaw rate | 0.0001 (rad/s)² | does not touch the floor |

So for turning, the gyro is trusted 25 times more than the wheels. All four
values are first guesses. Speeds are used and not positions, because the
position in `/odom` is only those speeds added up, and using both would count
the same evidence twice. The accelerometer is left out.

The EKF also takes over the `odom` to `base_link` transform, the robot's
position in the TF tree. `mecanum_odometry` still publishes `/odom`, but no
longer that transform: two publishers would make the robot jump between two
estimates.

## Setup

![The robot on the measuring line](images/floor_setup.webp)

- Date: 2026-12-22, on a flat wooden floor. Clock times are local time
  (UTC+3).
- A line on the floor with 0 in the middle and a mark at 1000 mm on each
  side. In the photo the front of the robot points left.
- **XT60 unplugged**: motors off, the robot was moved by hand. This is on
  purpose. With the wheels off the ground, the wheels would report a turn
  while the gyro correctly reports none, so fusion can only be tested when
  the robot really moves.
- Host: Raspberry Pi 5 on the robot, ROS 2 Jazzy, `robot_localization`
  3.8.4, powered from the official supply through an extension lead.
- Code under test: `feat/ekf` at d66ad1d. Firmware: 071e67e.
- Two launches of `hardware.launch.py`, at 15:27 (first push) and at 16:00
  (second push and turn).

## Results

| Check | Result | |
|---|---|---|
| EKF runs on the Pi | no warning or error in either launch | ✅ |
| Publishers of `odom` to `base_link` | 50.0 transforms per second, so one | ✅ |
| 1 m push, distance | EKF 966.8 mm, wheels 966.9 mm; marker by eye at 960 to 980 mm | ✅ |
| 90° turn, heading | EKF 92.9°, gyro 93.6°, wheels 78.2°; about 90° by eye | ✅ |
| Robot untouched | position does not move, heading drifts by 0.1 to 1.2° per minute | ✅ |

### The 90° turn

I turned the robot left on the spot over about 10 s, held it for 24 s, and
turned it back ([`data/turn_90`](data/turn_90)). While turning it I could
feel the wheels slip.

![90 degree turn](plots/turn_90.png)

**Top:** the heading from the three sources. **Bottom:** how far the wheels
and the EKF are from the gyro.

| | Held at 90° | After turning back |
|---|---|---|
| Gyro only | 93.6° | 2.0° |
| **EKF** | **92.9°** | **2.2°** |
| Wheels only | 78.2° | 2.6° |

- **The slip is visible as a number.** The wheels rolled for only 84% of the
  turn on the way out and 83% on the way back.
- **The filter weighs the sources as configured.** At the held position the
  EKF lies 4.4% of the way from the gyro to the wheels. A 25 to 1 trust
  ratio predicts 1/26 = 3.8%.
- **The end alone would have hidden the error.** The wheels finish at 2.6°,
  which looks fine, because the error on the way back cancelled the error on
  the way out. Only the pause at 90° shows it.
- **Why it matters.** With a heading that is 15° wrong, driving 1 m puts the
  robot 1 m × sin(15°) = 26 cm to the side of where it thinks it is.

The 84% is not a correction factor. It belongs to a turn by hand, where the
floor drives the wheels. Under motor power the wheels drive the robot and
the slip will be different, so nothing in the robot's geometry was changed.

### The 1 m push

![Second push, with marker](plots/push_1m_marker.png)

**Top:** distance along the line. The EKF lies exactly on the wheels,
because the gyro says nothing about distance. The orange band is where I
judged the marker on the robot to be. **Bottom:** heading. The push was not
perfectly straight, and the wheels read the small wobbles differently from
the gyro, by up to about 4°. The EKF follows the gyro.

| Push | EKF, farthest | Wheels, farthest | Position on the floor |
|---|---|---|---|
| First ([`push_1m`](data/push_1m)) | 847.7 mm | 847.2 mm | about 852 mm, worked out afterwards |
| Second ([`push_1m_marker`](data/push_1m_marker)) | 966.8 mm | 966.9 mm | 960 to 980 mm, by eye |

In the first push I stopped when the front wheels reached the 1000 mm mark,
not the middle of the robot. The front edge of the wheels is 100 mm (half
the wheelbase) + 48.3 mm (wheel radius) ahead of the middle, so the middle
was at about 1000 − 148.3 = 851.7 mm. For the second push I put a tape
marker on the middle of the robot. The plot of the first push is in
[`plots/push_1m.png`](plots/push_1m.png).

Neither position was measured with a tape measure at the time, and I gave
the 960 to 980 mm after seeing the robot's own number. So this shows that
the distance is right to within about 2%, not better.

### The distance reads about 1.3% short

This came out when I checked the recordings afterwards. The Nucleo's
internal clock is about 1.2% fast, so its "20 ms" tick is really about
19.75 ms (50.6 ticks per second). The firmware divides the encoder counts by
20 ms, so every speed it reports is slightly too low, and `mecanum_odometry`
multiplies that speed by the Pi's correct time.

Adding up the encoder counts directly, without any clock, gives the distance
the wheels really rolled:

| Push | `/odom` | From encoder counts | Difference |
|---|---|---|---|
| First | 847.2 mm | 860.1 mm | 12.9 mm |
| Second | 966.9 mm | 979.8 mm | 12.9 mm |

The EKF takes its distance from `/odom`, so it has the same error. The
measurement by eye is too coarse to confirm which number is right, but the
cause is known and the size matches the clock. `/joint_states` is not
affected, because it already uses the exact tick angle. The clock was listed
as a known issue before, but this effect on the odometry was not.

## Challenges and how they were handled

1. **The first push stopped at the wrong place.** The robot reported 847 mm
   for what I thought was 1 m. Before suspecting the odometry I checked what
   had been at the mark: the front wheels, not the middle. A marker on the
   middle of the robot fixed that for the second push.
2. **The gyro bias changed between sessions.** `gz` was 16.2 counts in
   the IMU session earlier that day and 1.7 counts here. A robot that turns slowly during calibration
   would look the same, so I averaged the yaw rate at rest for 20 s before
   going on: −0.35° per minute, so the new bias was right. The second launch
   gave 1.3 counts.
3. **The charger cable was too short.** One recording was stopped and
   deleted, and the Pi was moved to a longer extension lead. The log of the
   first launch therefore ends without a normal shutdown.
4. **Watchdog.** In the IMU session on the same day the Nucleo's watchdog
   tripped once when a node joined
   ([details](../2026-12-22_imu_topic/README.md#challenges-and-how-they-were-handled)).
   Here five programs joined running launches and it did not trip.

## Known limits and open items

- **Hand-pushed only.** The slip under motor power, and with it the right
  covariances, will be measured in the floor-driving sessions with a tape
  measure.
- **The covariances are first guesses.** The gyro's noise at rest is much
  lower than the value used (see the IMU session).
- **The gyro's scale has not been checked** against an exact angle. If it
  were off by 2%, 90° would read as 91.8°.
- **The 1.3% clock error** is still in `/odom`. It can be removed by running
  the Nucleo from its more accurate external clock.
- Sideways motion was not tested.

## Data file index

| File | Contents |
|------|----------|
| `data/launch_console.txt` | First launch, 15:27. Ends when the Pi was switched off. |
| `data/launch_console_2.txt` | Second launch, 16:00 to 16:32, with a clean shutdown. |
| `data/push_1m/` | Bag, 59 s, first push: `/imu/data_raw`, `/wheel_speeds`, `/odom`, `/odometry/filtered`, `/tf`. |
| `data/push_1m_marker/` | Bag, 118 s, second push with the marker. The same topics. |
| `data/turn_90/` | Bag, 89 s, the 90° turn. The same topics. |
| `data/*_result.txt` | Wheels against EKF, as printed on the bench. |
| `tools/compare_odom.py` | Prints wheels and EKF side by side for one bag. Needs ROS 2. |
| `tools/make_plots.py` | Regenerates the three plots and prints the figures quoted here. No ROS needed. |
| `plots/` | `push_1m.png`, `push_1m_marker.png`, `turn_90.png`. |
| `images/floor_setup.webp` | The robot on the measuring line. |

## Conclusion and next step

Wheel odometry alone lost 15° in a single 90° turn. With the gyro fused in,
the estimate stayed within about a degree of the gyro and close to the real turn.
That is the heading SLAM and Nav2 will build on. Next: move the bridge's
heartbeat to its own thread, so that a joining node cannot stop the robot,
then drive on battery and tune the filter on the floor.
