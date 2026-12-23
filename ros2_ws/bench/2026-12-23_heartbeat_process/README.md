# HB3: the heartbeat gets its own process (2026-12-23)

A `publish()` stuck in DDS for about 320 ms stopped the bridge's only thread,
so the heartbeat missed the Nucleo's 300 ms watchdog and the motors were
disarmed. The [9 Dec fix](../2026-12-09_bridge_heartbeat/) avoided this at
start-up, but on 22 Dec it happened
[in the middle of a run](../2026-12-22_imu_topic/#challenges-and-how-they-were-handled).
This session moved the heartbeat into its own process. Result: the bridge can
now be paused for 0.33 s, 20 times in a row, and the board stays armed, while a
bridge that is really dead still disarms the board after 1 s.

## Setup

- Raspberry Pi 5 on its wall charger, ROS 2 Jazzy with Fast DDS, Nucleo on the
  Pi's USB. **Battery unplugged (XT60 out)**: no motor had power, so these
  tests show the armed state (LD2), not wheels stopping.
- Firmware: `e152c59`. Bridge before: `5463cde`. Bridge after: `7fb829f`.
- LD2 was judged by eye.

## Why not a second thread

The plan was a heartbeat thread inside the bridge. That only works if a stuck
`publish()` lets other Python threads run, which the 9 Dec session had left
untested. [`gil_test.py`](tools/gil_test.py) checks it: a second thread notes
the time every 5 ms while the main thread makes one long call. A 200 MB message
makes `publish()` slow on purpose.

![Length of each call beside the longest silence of the second thread](plots/gil_test.png)

During `sleep()` the second thread kept its 5 ms rhythm. During `publish()` it
was silent for the whole call, 222 to 366 ms. `publish()` holds Python's global
interpreter lock (GIL), which only one thread can have at a time. The
[rclpy source](https://github.com/ros2/rclpy/blob/jazzy/rclpy/src/rclpy/publisher.cpp)
agrees: nothing releases the lock around the call. A second thread would have
frozen too, so the heartbeat needed its own process.

The test shows the lock is held during a long `publish()`. It does not
reproduce the DDS stall itself.

## What changed

```
before:  [ nucleo_bridge: ROS + heartbeat ] ---- USB ---- [ Nucleo ]

after:   [ nucleo_bridge: ROS ] -- pipe -- [ serial_keeper: heartbeat ] -- USB -- [ Nucleo ]
```

[`serial_keeper.py`](../../src/mecanum_control/mecanum_control/serial_keeper.py)
owns the USB port and does not use ROS. The bridge starts it, and gives it the
wheel goal every 100 ms. Each part watches the one before it:

| What fails | Who reacts | Reaction |
|---|---|---|
| Bridge pauses for less than 0.5 s | nobody | The last goal stays in force |
| Bridge silent for 0.5 s | keeper | Wheels ramp to zero |
| Bridge silent for 1 s, or gone | keeper | `E,0`, then it exits, which ends the launch |
| Keeper, Pi or USB cable | Nucleo | 300 ms command watchdog |
| Nucleo program | Nucleo | [Crash handler and hardware watchdog](../../../firmware/stm32/nucleo_f446re/bench/2026-12-23_hang_protection/) |

**The price:** a bridge that freezes for good now stops the robot later. Before,
the drivers were cut after 0.3 s. Now the ramp to zero starts after 0.5 s. At
0.1 m/s that is about 2 cm more, plus the ramp.

## Results on the robot

| Test | What was done | Result |
|---|---|---|
| 1 | Bridge paused for 0.33 s, 20 times, while armed | LD2 stayed on, no `S,TIMEOUT` |
| 2 | Bridge paused for 5 s | LD2 off after about 1 s. The keeper reported `bridge silent for 1.0 s, disarming`, and the launch ended when the bridge woke up |
| 3 | 10 `ros2 topic hz` programs joined and left, 5 s each | LD2 stayed on |
| 4 | Keeper killed with `kill -9` | LD2 off almost at once (the Nucleo's own watchdog), and the launch ended |

Test 1 is the evidence for the fix. Test 3 repeats the situation of 22 Dec, but
the real stall is rare and nothing shows whether one happened in those 10 joins.

The pause was made with signals, from a second terminal:

```bash
P=$(pgrep -f lib/mecanum_control/nucleo_bridge)
# test 1
for i in $(seq 20); do kill -STOP $P; sleep 0.33; echo "freeze $i: $(ps -o stat= -p $P)"; kill -CONT $P; sleep 1; done
# test 2
kill -STOP $P; sleep 5; kill -CONT $P
# test 3
for i in $(seq 10); do timeout -s INT 5 ros2 topic hz /wheel_speeds > /dev/null 2>&1; done
# test 4
pkill -9 -f mecanum_control.serial_keeper
```

The state `T` in `stall_test.txt` confirms that the bridge was really stopped.

Before the bench, the same cases ran against a simulated Nucleo on a
pseudo-terminal. There the old bridge tripped by the third 0.33 s pause. With
the new one the longest heartbeat gap in 20 pauses was 101 ms. `colcon test` on
the Pi: 68 tests, 0 failures, 1 skipped.

## Limits

- Not yet tested with turning wheels. That comes with the first powered
  wheels-up check.
- `arm_delay` stays at 5 s. It is now a second layer, and the gyro calibration
  uses that time.
- The cause of the stall inside DDS is still unknown. The bridge's topics still
  pause when it happens. Only the heartbeat is protected.

## Files

| File | Content |
|---|---|
| `data/launch_check.txt` | Old bridge with the new firmware: armed for over 2.5 minutes, no trip |
| `data/gil_test.txt` | Output of `gil_test.py` on the Pi |
| `data/stall_test.txt`, `data/stall_launch.txt` | Test 1: the 20 pauses, and the launch console |
| `data/frozen_launch.txt` | Test 2: launch console |
| `data/join_launch.txt` | Tests 3 and 4: launch console |
| `tools/gil_test.py` | The thread test |
| `tools/make_plot.py` | Draws the plot from `gil_test.txt` |
