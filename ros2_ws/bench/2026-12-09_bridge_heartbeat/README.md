# HB1 and HB2: watchdog trips after arming, found and fixed (2026-12-09)

On 2026-11-18 the Nucleo's command watchdog tripped shortly after arming
in 2 of 9 launches of `hardware.launch.py`. The board disarmed itself and
stayed off while the rest of the ROS 2 stack kept running. This session
found the cause and verified a fix on the robot. Cause: during the first
few seconds after launch, while the ROS 2 nodes are still finding each
other, a single `publish()` call in `nucleo_bridge` sometimes blocked the
node's only thread for about 320 ms, so the 100 ms heartbeat to the board
was late enough to trip its 300 ms watchdog. Fix: the bridge now finishes
its start-up handshake disarmed and sends the arm command 5 s later, after
that start-up window, so the watchdog is not yet running when the stall
happens. Result: 0 trips in 20 launches with the fix, against 9 in 40
launches before it under the same conditions.

HB1 is the investigation (instrumented launch loops), HB2 the verification
of the fix.

Code: [`nucleo_bridge.py`](../../src/mecanum_control/mecanum_control/nucleo_bridge.py),
[`nucleo_bridge.yaml`](../../src/mecanum_bringup/config/nucleo_bridge.yaml),
[`test_nucleo_bridge.py`](../../src/mecanum_control/test/test_nucleo_bridge.py).
Commits: [ba50ccb](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/ba50ccb)
(the fix: arm after `arm_delay`),
[957820f](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/957820f)
(bench data: console logs and the instrumentation diff) and
[db97981](https://github.com/KamalaIssack/Mecanum-wheel-mobile-robot-project/commit/db97981)
(the bag gap-finder script).

## Background: the safety chain

Three pieces of timing decide whether the board stays armed.

- **The firmware watchdog.** A watchdog is a timer that has to be reset
  regularly, and acts if it is not. On the Nucleo, every valid `C` command
  line resets it. If none arrives for 300 ms while the board is armed, the
  firmware disarms the motors, sends `S,TIMEOUT` and latches: only a new
  `E,1` (arm) command can turn the motors back on
  ([`main.c:1090`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L1090)).
- **The heartbeat.** `nucleo_bridge` sends a `C` line every 100 ms, whether
  or not a new wheel command has arrived. That steady stream is the
  heartbeat that keeps the watchdog from firing.
- **One thread.** The bridge runs on rclpy's single-threaded executor. An
  executor is the part of ROS 2 that runs a node's callbacks; this one runs
  them one at a time on one thread. The bridge has three callbacks:
  `read_serial` (a 10 ms timer that reads the serial port and publishes
  `/wheel_speeds` and `/joint_states`), `send_heartbeat` (the 100 ms timer)
  and `on_cmd` (new wheel commands). While one runs, the others wait.

So a heartbeat has to be at least 200 ms late (more than 300 ms after the
previous one) to trip the watchdog, and anything that holds the bridge's
thread for that long will do it.

The symptom on 2026-11-18: 2 of 9 launches tripped, 0.858 s and 2.852 s
after arming (times from the bridge's own log files; the 18 Nov write-up
quotes them as 0.86 s and 2.86 s). In both, the rest of the stack kept
running, so later commands had no effect. See the
[18 Nov write-up, challenge 2](../2026-11-18_hardware_launch/README.md#challenges-and-how-they-were-handled),
which also records the firmware-side review that ruled out the Nucleo.

## Setup

- Date: 2026-12-09, on the bench. Clock times are local time (UTC+3).
- Robot on its stand, **XT60 unplugged**: no motor power. The bridge arms
  the board (LD2 lights), but nothing can move.
- Host: Raspberry Pi 5, Ubuntu 24.04 LTS, ROS 2 Jazzy. Middleware: the
  default, Fast DDS (`RMW_IMPLEMENTATION` not set). DDS (Data Distribution
  Service) is the networking layer under ROS 2 that carries every topic
  between processes.
- Link: Nucleo-F446RE on the Pi's USB, `/dev/ttyACM0`, 115200 8N1.
- Firmware: unchanged since the 18 Nov session (commit 47b3292, PI control,
  Kp 10 / Ki 100).
- Code under test: loops 1, 2 and 4 ran a temporary instrumented copy of
  the bridge as it was on 18 Nov (see Step 3). The fix loop ran
  `ba50ccb`, without instrumentation.
- Each loop: 20 launches of `hardware.launch.py`, each stopped with SIGINT
  after 15 s, with a 3 s pause between launches. The exact command:

  ```
  for i in $(seq 1 20); do echo "=== run $i $(date +%H:%M:%S) ==="; timeout -s INT -k 10 15 ros2 launch mecanum_bringup hardware.launch.py; sleep 3; done 2>&1 | tee <file>
  ```

- Foxglove was not connected in any loop (see Challenges, item 5).

## Investigation, step by step

### Step 1: candidates from reading the code

Three ways were found for the bridge's single thread to stop long enough:

1. **A blocking `ser.write()`.** The serial port is opened with no
   `write_timeout`, so a write that cannot complete would wait forever.
2. **A `publish()` waiting inside DDS** while the nodes discover each
   other after start-up. Discovery is the phase in which each DDS
   participant announces itself and its topics, and publishers and
   subscribers are matched. It is busiest in the first seconds after a
   launch.
3. **A step in the system clock.** rclpy timers run on ROS time, which is
   system time, so a clock jump could delay the timers without the thread
   being busy at all.

### Step 2: the 18 Nov bag

The 18 Nov recording (a rosbag2 bag of `/cmd_vel`, `/wheel_speeds_cmd`,
`/wheel_speeds` and `/odom`) covered both trips. The exact arming and trip
times came from the bridge's own log files on the Pi. These are not in the
per-launch folders that `ros2 launch` prints, but in
`~/.ros/log/python3_<pid>_<ms>.log`, because the bridge is a Python
process.

The key idea: `/wheel_speeds` is published by `read_serial`, on the same
thread as the heartbeat, so if that thread stalls there must be a hole in
`/wheel_speeds` too. `/odom` comes from a separate process
(`mecanum_odometry`) at the same 50 Hz rate, so it is the control.

| Hole in `/wheel_speeds` | Hole in `/odom` | Meaning |
|---|---|---|
| no | no | The bridge's thread kept running: the heartbeat was not held up on the Pi. |
| yes | no | The bridge's own thread stalled; the rest of the Pi carried on. |
| yes | yes | Something system-wide: a clock step, the whole Pi stalling, or the recorder. |

[`tools/find_gaps.py`](tools/find_gaps.py) lists every gap over 60 ms
(three 50 Hz periods) in both topics, from 1 s before arming to 1 s after
the logged trip. Trip B (armed 18:14:23.423 UTC+3, trip logged 2.852 s
later), on the full bag:

```
armed at +0.000 s, trip logged at +2.852 s (the trip itself can be earlier)

/wheel_speeds: 158 messages in the window
  first at +0.740 s, last at +3.840 s
  gap of  345 ms starting at +2.500 s
  longest gap: 345 ms

/odom: 164 messages in the window
  first at +0.608 s, last at +3.838 s
  no gap longer than 60 ms
  longest gap: 21 ms
```

Conclusion for trip B: the bridge's own thread stalled for 345 ms, ending
7 ms before the trip was logged, while `/odom` kept arriving every 20 ms.
A clock step and a stall of the whole Pi are ruled out, because either
would have opened a hole in `/odom` as well.

Trip A (armed 18:08:56.631 UTC+3, trip logged 0.858 s later) could not be
read: the recorder's first `/wheel_speeds` message is at +0.859 s, 1 ms
after the trip was logged. That is consistent with DDS discovery delaying
the recorder's subscription, or with the same stall, and the bag cannot
tell the two apart.

The full 92 MB bag is not committed; it is kept on the Pi. The bag slices
committed with the 18 Nov write-up start minutes after the trips, so they
do not cover these moments, and `find_gaps.py` cannot be re-run from the
repository alone.

### Step 3: instrumentation

To see what the thread was doing, a temporary version of the bridge timed
the calls that could stall it. It was never committed; the changes are kept
as [`data/hb1_instrumentation.diff`](data/hb1_instrumentation.diff), and
every added line is marked `HB1`. It timed:

- every `ser.write()` (candidate 1),
- every `publish()` on `/wheel_speeds`, `/joint_states` and `/nucleo_status`
  (candidate 2),
- the whole `read_serial` callback, with the number of serial lines it
  handled,
- Python's garbage collector (Python pauses now and then to free unused
  memory, and that pause holds the thread too),
- the interval between heartbeats, measured from arming, so a stall right
  after `E,1` is caught as well.

All durations use `time.monotonic()`, which never jumps with the wall
clock. A line starting with `HB1` is logged only when something is slow:

- **50 ms for a call:** a healthy write or publish takes well under 1 ms,
  so 50 ms cannot fire on normal jitter, yet it is far below the 300 ms
  watchdog.
- **150 ms between heartbeats:** heartbeats are 100 ms apart, so 150 ms
  means one came at least 50 ms late, a near-miss with the same cause as a
  trip but without the trip.

### Step 4: the launch loops

Three instrumented loops of 20 launches were run. Each stall below is one
`HB1 slow publish` line; its onset is the time the stuck `publish()`
started (log time minus its length), in seconds after the end of the
start-up handshake (the `nucleo_bridge armed on ...` line, which in this
version was logged straight after the handshake armed the board). "Gap" is
the late-heartbeat interval logged just after the stall. All figures are
printed by [`tools/summarise_logs.py`](tools/summarise_logs.py).

| Loop (file) | Condition | Trips | Stalls: run, topic, length, onset, heartbeat gap |
|---|---|---|---|
| 1 ([`loop1_console.txt`](data/loop1_console.txt)) | bag recorder on, sync | 3 of 20 | run 1 `/wheel_speeds` 323 ms at 0.669 s, gap 428 ms; run 8 `/wheel_speeds` 329 ms at 2.519 s, gap 377 ms; run 9 `/wheel_speeds` 322 ms at 2.989 s, gap 358 ms |
| 2 ([`loop2_console.txt`](data/loop2_console.txt)) | recorder off, sync | 6 of 20 | runs 1, 3, 8, 13, 14, 15, all `/wheel_speeds`: 324, 328, 317, 322, 330, 321 ms at 2.590, 2.880, 2.610, 2.899, 3.010, 3.069 s; gaps 345, 431, 355, 351, 370, 424 ms |
| 4 ([`loop4_console.txt`](data/loop4_console.txt)) | recorder off, `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS` | 1 of 20 | run 8 `/joint_states` 132 ms at 3.180 s, gap 234 ms, **no trip**; run 16 `/joint_states` 313 ms at 3.069 s, gap 413 ms, trip |
| fix ([`fix_console.txt`](data/fix_console.txt)) | `arm_delay` 5.0 s, sync, recorder off | 0 of 20 | no instrumentation in this version; 20 of 20 launches logged `nucleo_bridge armed`, 4.988 to 5.000 s after `ready` |

"Sync" is Fast DDS's default synchronous publishing, in which `publish()`
hands the message to the network inside the call. In asynchronous mode a
separate DDS thread sends it, so `publish()` should return at once.

What the loops showed:

- **Every trip was preceded by a single stuck `publish()`**, 313 to 330 ms
  long (317 to 330 ms in synchronous mode). In each of the 10 trips, the
  slow publish, the slow `read_serial` and the late heartbeat are logged
  within 23 ms of the `S,TIMEOUT` report. The heartbeat gap
  is always longer than the stall because it also includes the time since
  the previous heartbeat, up to 100 ms.
- **`write()` was never slow** in any loop: no `HB1 slow write` line in 60
  launches. Candidate 1 is ruled out.
- **The stall always came early:** 0.669 to 3.069 s after the handshake in
  synchronous mode, and 3.069 and 3.180 s in asynchronous mode. No stall
  was logged later in any run, although each run lasted about 13 s after
  the handshake.
- **The bag recorder was not the trigger.** I had suspected that the
  recorder subscribing to the bridge's topics caused the stall. With the
  recorder off (loop 2), the trips did not stop: 6 of 20 against 3 of 20
  with it on. The hypothesis was dropped. (Loop 1 shows the recorder's
  `/events/write_split` topic being advertised in all 20 runs; loops 2, 4
  and the fix loop show it in none.)
- **Asynchronous publishing reduced the trips but did not remove them:** 1
  trip and 1 near-miss in 20 launches. The near-miss (run 8, a 132 ms
  stall with a 234 ms heartbeat gap) is the same event, short enough to
  pass.
- The `HB1 slow garbage collection` lines (23 of them, 52 to 91 ms, in
  loops 1 and 4) were all logged after the SIGINT, while the bridge was
  shutting down, so none of them could have delayed a heartbeat.

**Why the topic name changes.** In synchronous mode all 9 stalls hit
`/wheel_speeds`. Each `read_serial` call publishes `/wheel_speeds` first
and `/joint_states` second, so a block that begins between callbacks is
met by the `/wheel_speeds` publish, the first one to run. In asynchronous
mode both stalls hit `/joint_states` instead. So the block is not tied to
one topic: it points to something inside DDS that holds publishing for the
whole process for a while, during the start-up period. That fits candidate
2, DDS discovery.

What was not found: the internal DDS mechanism that produces a stall of a
nearly constant ~320 ms. The fix does not depend on it, but it is not
explained.

**Why there is no loop 3.** Loop 3 was a planned side-test of whether a
`publish()` stuck inside DDS still holds Python's GIL (the global
interpreter lock, which lets only one Python thread run at a time). That
matters only for the heartbeat-thread alternative below, not for the fix
chosen, so it was skipped. The numbering was kept so the file names match
the notes taken on the day.

### Ruled out

| Candidate | Evidence |
|---|---|
| Blocking USB `ser.write()` | No `HB1 slow write` line in 60 instrumented launches, including all 10 trips. |
| A step in the system clock | 18 Nov trip B: a 345 ms hole in `/wheel_speeds` while `/odom`, from another process, kept arriving every 20 ms (longest gap 21 ms). The HB1 durations are measured with `time.monotonic()`, which a clock step does not move. |
| The whole Pi stalling | Same 18 Nov evidence: `/odom` did not pause. |
| The bag recorder as the trigger | Loop 2, recorder off: 6 trips in 20. |
| Foxglove | Not connected in any loop, yet 10 trips in 60 instrumented launches. `foxglove_bridge` itself was running, as part of `hardware.launch.py`. |
| Garbage collection | All 23 slow collections were logged after SIGINT. |

## The fix (commit `ba50ccb`)

**What changed.** The start-up handshake (newline, `E,0`, then the `K` and
`I` gains, each confirmed by its reply) now ends with the board
**disarmed**. A one-shot timer then sends `E,1` `arm_delay` seconds later
([`arm_board`](../../src/mecanum_control/mecanum_control/nucleo_bridge.py#L250)).
`arm_delay` is a new parameter, 5.0 s in
[`nucleo_bridge.yaml`](../../src/mecanum_bringup/config/nucleo_bridge.yaml#L33).

**Why this works.** The firmware watchdog only runs while the board is
armed (the `motors_armed &&` test in
[`main.c:1090`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L1090)),
and `motors_arm()` restarts its timer, so arming never inherits an old
timestamp
([`main.c:931`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L931)).
Every stall observed began by 3.180 s after the handshake, so with
`arm_delay` at 5.0 s the start-up stalls happen while the watchdog is off.
A stall that comes then delays a heartbeat that nobody is waiting for.

**Not waiting for the reply.** `arm_board()` sends `E,1` and returns
without waiting for `S,ARMED`, because blocking the executor is exactly
the fault being fixed. The `S,ARMED` reply arrives through `read_serial`
like any other line. If it has not come within `ack_timeout` (0.5 s),
`send_heartbeat` raises `BridgeError`
([`nucleo_bridge.py:297`](../../src/mecanum_control/mecanum_control/nucleo_bridge.py#L297)),
the bridge stops the board and exits, and `on_exit=Shutdown` ends the
whole launch, as the old handshake did when a reply was missing.

**No jump at arming.** `command_goal()`
([`nucleo_bridge.py:101`](../../src/mecanum_control/mecanum_control/nucleo_bridge.py#L101))
keeps the ramp at zero while the board is not armed. Without it, a command
sent during the 5 s delay would ramp up unseen, and the first `C` line
after arming would jump straight to that speed. Two new unit tests cover
it: a disarmed board gets zeros even with a fresh command, and an armed
board gets the command
([`test_nucleo_bridge.py:81`](../../src/mecanum_control/test/test_nucleo_bridge.py#L81)).

**Alternatives considered:**

| Alternative | Decision |
|---|---|
| Raise the firmware watchdog above the ~430 ms worst gap seen | Rejected: it weakens the safety layer for every other failure, to hide a host-side delay. |
| Fast DDS asynchronous publishing | Rejected as the fix: loop 4 still tripped 1 time in 20. |
| Send the heartbeat from its own thread, off the executor | The most general fix, deferred. It is a larger change, and it only helps if a `publish()` stuck in DDS releases Python's GIL, which was not tested (loop 3 was skipped). |

## HB2: verification

The fix loop ([`fix_console.txt`](data/fix_console.txt)) used the same
setup and the same command as loops 1, 2 and 4, with `ba50ccb` installed,
the recorder off and Fast DDS in its default synchronous mode.

- 20 of 20 launches armed. In every run the bridge logged
  `nucleo_bridge armed` (logged when the board's `S,ARMED` reply arrives)
  4.988 to 5.000 s after `nucleo_bridge ready`.
- 0 watchdog trips, and no `no S,ARMED reply` error.

**Is 0 in 20 just luck?** Before the fix, loops 1 and 2 (both in the
default synchronous mode) gave 9 trips in 40 launches, a rate of
9 / 40 = 22.5%. If the fix changed nothing, each launch would stay clean
with probability 1 - 0.225 = 0.775, and 20 clean launches in a row would
happen with probability 0.775^20, about 0.006 (0.6%). This assumes the
launches are independent and the rate is the same from loop to loop; it
is a strong sign that the fix works, not a proof that the trip can never
happen.

**Unit tests:** `colcon test --packages-select mecanum_control` on the Pi:
34 tests, 0 errors, 0 failures, 1 skipped, including the two new
`command_goal` tests. (This result is from the Pi's terminal; its output
is not committed.)

## Plots

Both plots are drawn by [`tools/make_plots.py`](tools/make_plots.py) from
the console logs only.

### `plots/trips_per_loop.png`

![Watchdog trips per loop](plots/trips_per_loop.png)

Watchdog trips out of 20 launches, one bar per loop, labelled "n of 20".
The first three bars are the state before the fix under three conditions;
the last is the fix. What to notice: switching off the recorder did not
help (6 against 3), asynchronous publishing helped but still tripped, and
the fix brought it to 0 of 20. With 20 launches per bar, the differences
between the first three bars are small numbers and should not be read as
precise rates.

### `plots/stall_onset.png`

![Stall onset against stall length](plots/stall_onset.png)

One marker per stuck `publish()` logged by the instrumentation (11 in
total): x is when the stall began, in seconds after the end of the
handshake, and y is how long the call took. Filled markers are stalls that
tripped the watchdog; the hollow diamond is the asynchronous-mode
near-miss. Colour and marker shape both show the loop. The horizontal
dashed line is the firmware watchdog (300 ms), the vertical dashed line is
where the fix now sends `E,1` (5.0 s).

What to notice: every stall lies well to the left of the 5 s line, between
0.669 and 3.180 s, and all but the near-miss sit just above 300 ms (313 to
330 ms). Note that
the 300 ms line is a guide, not the exact trip rule: the watchdog counts
from the last `C` line, so what trips it is the heartbeat gap (the stall
plus the time since the previous heartbeat), which is in the table above.

## Known limits and open items

- **A stall later in a run is not covered.** If DDS discovery starts again
  mid-run, for example when a new node such as teleop or Nav2 joins, the
  same stall could come while the board is armed. It stays fail-safe: the
  board disarms and the latch holds, so the motors stay off. The general
  fix is to move the heartbeat off the executor thread. This was not
  tested in this session.
- **Commands are ignored for the first 5 s** after launch, while the board
  is still disarmed.
- **The DDS-internal cause of the ~320 ms stall is not identified.**
- **Checked on 2026-12-10: can the firmware lose its `S,TIMEOUT` status
  message?** The
  [27 Nov firmware state report](../../../firmware/stm32/nucleo_f446re/mecanum_drive/FIRMWARE_STATE_REPORT_2026-11-27.md#16-known-issues-todos-and-inconsistencies-current)
  (section 16, item 6) notes that the single-slot status mailbox can drop
  an event. Reading `main.c` shows it cannot leave the host believing the
  board is armed when it is not. The read-and-clear race
  ([`main.c:370`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L370)
  to
  [`main.c:371`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L371))
  needs another event already waiting when the watchdog fires, and none
  can be: right after `S,ARMED` the watchdog timer has just restarted
  ([`main.c:931`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L931)),
  and after `S,DISARMED` or `S,TIMEOUT` the watchdog is off until the next
  arm
  ([`main.c:1090`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L1090)).
  An `E,1` or `E,0` parsed in the same pass can replace a pending
  `TIMEOUT`
  ([`main.c:1197`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L1197)
  to
  [`main.c:1198`](../../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c#L1198)),
  but the line then sent reports the board's real state, and the bridge
  sends `E,1` only once, after `arm_delay`. In the 60 instrumented runs,
  all 10 heartbeat gaps over 300 ms produced an `S,TIMEOUT`, and the one
  234 ms gap did not. No firmware change for now. What remains is that
  the host cannot ask whether the board is armed (`C` lines are
  acknowledged while disarmed, report item 4), so a status line lost in
  transport would leave the motors off without the bridge knowing. That
  is fail-safe, but silent. An armed flag in the `V` line, or a query
  command, is planned for the next firmware change.

## Challenges and how they were handled

1. **The bridge's logs were not where expected.** The per-launch folders
   that `ros2 launch` prints hold the launch log, but the bridge's own log
   was in `~/.ros/log/python3_<pid>_<ms>.log`. Those files gave the exact
   18 Nov arming and trip times used in Step 2.
2. **The committed 18 Nov bag slices did not cover the trip moments.** They
   were cut to show the commands ignored after each trip, minutes later.
   The full 92 MB bag, still on the Pi, was used instead.
3. **The bag-recorder hypothesis was wrong.** The first loop ran with the
   recorder on, and I suspected it. Loop 2, with the recorder off, tripped
   6 times in 20, so it was dropped.
4. **My first reading of "always `/wheel_speeds`" was wrong.** After loops
   1 and 2 it looked like a problem with that one topic. The asynchronous
   loop put both stalls on `/joint_states`, which showed that the topic
   name only reflects which publish happens to be running when DDS blocks.
5. **Foxglove was pointed at the wrong address.** Foxglove was set to
   `ws://localhost:8765`, the Codespace's address, instead of the Pi, so it
   never connected. This turned out to be useful: the trips happened
   without any Foxglove client, so Foxglove is not needed to trigger the
   stall.
6. **Old raw data on the Pi was in the way of a `git pull`.** The Pi held
   the untracked raw data of 18 Nov at the same path as the bench folder
   later committed on main. It was moved to
   `~/bench_raw_2026-11-18_hardware_launch` before updating the Pi, so
   nothing was overwritten.

## Data file index

| File | Contents |
|------|----------|
| `data/loop1_console.txt` | Loop 1, 16:46 to 16:52: bag recorder on, synchronous, instrumented bridge. Console of 20 launches, 897 lines, 85 KB. |
| `data/loop2_console.txt` | Loop 2, 17:04 to 17:10: recorder off, synchronous, instrumented bridge. 870 lines, 82 KB. |
| `data/loop4_console.txt` | Loop 4, 17:22 to 17:29: recorder off, `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS`, instrumented bridge. 856 lines, 81 KB. |
| `data/fix_console.txt` | Fix loop, 17:49 to 17:55: `ba50ccb` with `arm_delay` 5.0 s, recorder off, synchronous, no instrumentation. 852 lines, 81 KB. |
| `data/hb1_instrumentation.diff` | The temporary timing instrumentation, as a diff against the bridge of 18 Nov. Never committed as code. 7 KB. |
| `tools/find_gaps.py` | Finds holes in `/wheel_speeds` and `/odom` around one trip in a bag. Needs ROS 2. |
| `tools/summarise_logs.py` | Parses the four console logs and prints every stall, late heartbeat and trip per run, and the totals. Standard library only. |
| `tools/make_plots.py` | Regenerates both plots from the console logs, using `summarise_logs.py`'s parsing. Needs matplotlib. |
| `plots/trips_per_loop.png` | Watchdog trips per loop of 20 launches. |
| `plots/stall_onset.png` | Every stall: onset against length, with the watchdog and `arm_delay` marked. |

Not committed: the full 18 Nov bag (92 MB) and the bag recorded during
loop 1. Both are kept on the Pi.

## Conclusion and next step

The watchdog trips after arming came from a `publish()` that blocked
`nucleo_bridge`'s only thread for about 320 ms during DDS start-up
discovery, starting between 0.669 and 3.180 s after the handshake. Arming
the board 5 s after the handshake moves that window to a time when the
watchdog is off: 0 trips in 20 launches, against 9 in 40 before. A stall
later in a run is still possible and still fail-safe; moving the heartbeat
to its own thread remains the general fix. Next: the IMU work (Step 8).
