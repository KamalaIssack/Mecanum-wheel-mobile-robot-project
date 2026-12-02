# Mecanum Kinematics: From Geometry to Odometry

This guide derives the mathematics of this robot's four-wheel mecanum drive, step by step, from the shape of one wheel to the pose published on `/odom`. Every equation is tied to the code that implements it, and every number uses this robot's measured values.

## Contents

- [Quick reference](#quick-reference)
- [1. Purpose and how to read this document](#1-purpose-and-how-to-read-this-document)
- [2. Symbols and units](#2-symbols-and-units)
- [3. Robot geometry and frames](#3-robot-geometry-and-frames)
- [4. One mecanum wheel](#4-one-mecanum-wheel)
- [5. Body motion to contact-point velocity](#5-body-motion-to-contact-point-velocity)
- [6. Inverse kinematics step by step](#6-inverse-kinematics-step-by-step)
- [7. Forward kinematics](#7-forward-kinematics)
- [8. The redundant fourth wheel](#8-the-redundant-fourth-wheel)
- [9. Worked examples](#9-worked-examples)
- [10. Limits and saturation](#10-limits-and-saturation)
- [11. Encoder counts to wheel speed](#11-encoder-counts-to-wheel-speed)
- [12. Odometry](#12-odometry)
- [13. Equations to code](#13-equations-to-code)
- [14. Validation](#14-validation)
- [15. Modelling assumptions and limitations](#15-modelling-assumptions-and-limitations)
- [16. Future work](#16-future-work)
- [17. References](#17-references)

## Quick reference

Inputs are the body velocities in `base_link`: forward speed $`v_x`$ (m/s), leftward speed $`v_y`$ (m/s) and counter-clockwise yaw rate $`\omega_z`$ (rad/s). Outputs are the four wheel speeds $`\omega_{FL}, \omega_{FR}, \omega_{RL}, \omega_{RR}`$ in rad/s, positive when the wheel rolls the robot forward. $`r`$ is the wheel radius and $`L`$ is the sum of the half-wheelbase and the half-track.

| Constant | Value |
|---|---|
| $`r`$ | 0.0483 m |
| $`L = l_x + l_y`$ | 0.100 m + 0.100 m = 0.200 m |

Inverse kinematics (body velocity to wheel speeds):

```math
\begin{aligned}
\omega_{FL} &= \frac{v_x - v_y - L\,\omega_z}{r} \\
\omega_{FR} &= \frac{v_x + v_y + L\,\omega_z}{r} \\
\omega_{RL} &= \frac{v_x + v_y - L\,\omega_z}{r} \\
\omega_{RR} &= \frac{v_x - v_y + L\,\omega_z}{r}
\end{aligned}
```

Forward kinematics (wheel speeds to body velocity):

```math
\begin{aligned}
v_x &= \frac{r}{4}\left(\omega_{FL} + \omega_{FR} + \omega_{RL} + \omega_{RR}\right) \\
v_y &= \frac{r}{4}\left(-\omega_{FL} + \omega_{FR} + \omega_{RL} - \omega_{RR}\right) \\
\omega_z &= \frac{r}{4L}\left(-\omega_{FL} + \omega_{FR} - \omega_{RL} + \omega_{RR}\right)
\end{aligned}
```

## 1. Purpose and how to read this document

A mecanum robot can drive forward, slide sideways and turn on the spot, all at once, by choosing four wheel speeds. Two questions follow:

- **Inverse kinematics**: given the motion I want, what speed must each wheel turn at? The `mecanum_kinematics` node answers this for every `/cmd_vel` message.
- **Forward kinematics**: given the speeds the wheels actually turned at, how did the robot move? The `mecanum_odometry` node answers this 50 times a second and integrates the answer into a pose.

The guide assumes you know vectors, matrices and basic trigonometry. It builds everything else in order, so sections 3 to 8 are best read in sequence. Sections 9 to 12 apply the result to this robot (numbers, limits, sensors, odometry), section 13 maps each equation to the code, and section 14 lists the evidence that the signs are right.

Conventions used throughout:

- Frames follow [REP-103](https://www.ros.org/reps/rep-0103.html): $`x`$ forward, $`y`$ left, $`z`$ up, and counter-clockwise (CCW) yaw seen from above is positive. The frame chain follows [REP-105](https://www.ros.org/reps/rep-0105.html): `odom` to `base_link`.
- Wheel order is always FL, FR, RL, RR (front-left, front-right, rear-left, rear-right): in the equations, in the `WheelSpeeds` message, in the serial lines and in every table.
- Wheel speeds are in rad/s. A positive wheel speed always means "this wheel, on its own, would push the robot forward". The firmware arranges this for every wheel (section 11).

## 2. Symbols and units

| Symbol | Meaning | Unit | Value for this robot |
|---|---|---|---|
| $`v_x`$ | Body velocity along $`x`$ (forward) | m/s | input |
| $`v_y`$ | Body velocity along $`y`$ (left) | m/s | input |
| $`\omega_z`$ | Body yaw rate about $`z`$, CCW positive | rad/s | input |
| $`\boldsymbol{\xi}`$ | Body twist, the column $`(v_x, v_y, \omega_z)^T`$ | mixed | |
| $`r`$ | Wheel radius used by all kinematics | m | 0.0483 |
| $`l_x`$ | Half-wheelbase: distance along $`x`$ from `base_link` to each wheel | m | 0.100 |
| $`l_y`$ | Half-track: distance along $`y`$ from `base_link` to each wheel | m | 0.100 |
| $`L`$ | Lever-arm sum $`l_x + l_y`$ | m | 0.200 |
| $`i`$ | Wheel index: FL, FR, RL or RR | | |
| $`(x_i, y_i)`$ | Position of wheel $`i`$'s contact point in `base_link` | m | $`(\pm l_x, \pm l_y)`$ |
| $`\omega_i`$ | Speed of wheel $`i`$, positive for forward roll | rad/s | |
| $`\boldsymbol{\omega}`$ | Wheel-speed column $`(\omega_{FL}, \omega_{FR}, \omega_{RL}, \omega_{RR})^T`$ | rad/s | |
| $`\mathbf{v}_i`$ | Horizontal velocity of the body at wheel $`i`$'s contact point | m/s | |
| $`\mathbf{a}_i`$ | Unit vector along the axis of the roller touching the floor at wheel $`i`$ | | |
| $`J`$ | 4x3 inverse-kinematics matrix, $`\boldsymbol{\omega} = J\boldsymbol{\xi}`$ | | section 6 |
| $`J^{+}`$ | 3x4 pseudoinverse, $`\boldsymbol{\xi} = J^{+}\boldsymbol{\omega}`$ | | section 7 |
| $`\mathbf{n}`$ | Left null vector of $`J`$ | | $`(1, 1, -1, -1)^T`$ |
| $`N`$ | Encoder counts per wheel revolution: 11 PPR x 4 (quadrature) x 21.3 (gearbox) | counts/rev | 937.2 |
| $`f`$ | Firmware sample rate (TIM6) | Hz | 50 |
| $`T_s`$ | Firmware sample period $`1/f`$ | s | 0.02 |
| $`\Delta c`$ | Signed encoder count change in one sample period | counts | |
| $`x, y, \theta`$ | Robot pose in `odom`: position and heading (yaw) | m, m, rad | integrated |
| $`\Delta t`$ | Odometry step, measured on the Pi clock | s | nominal 0.02 |
| $`q_z, q_w`$ | Non-zero components of the yaw quaternion | | |

A note on the radius: the URDF gives the wheel cylinder (visual, collision and inertia) a radius of 0.0484 m (`wheel_radius_geom`), while the Gazebo MecanumDrive plugin, `mecanum_kinematics` and `mecanum_odometry` all use 0.0483 m. On the real robot only 0.0483 matters. In simulation, the wheels roll on a 0.0484 m cylinder while the model assumes 0.0483 m, so for a given wheel speed the simulated contact rolls 0.0484 / 0.0483 = 1.00207 times as far, about 0.21% more, in the rolling direction. How closely the simulated base follows that rolling contact, especially sideways, depends on Gazebo's contact model and has not been measured.

## 3. Robot geometry and frames

`base_link` sits on the floor, directly below the centre of the 200 mm x 200 mm square formed by the four wheel contact points. Each wheel is $`l_x = 0.100`$ m ahead of or behind it and $`l_y = 0.100`$ m to its left or right.

Top view, front of the robot at the top of the page. Each box is a wheel, and the stroke inside it is the direction of the **upper rollers, the ones you see when you look down on the robot**:

```text
                          +x (forward)
                           ^
     FL (+lx, +ly)         |         FR (+lx, -ly)
        +-------+          |          +-------+
        |   \   |          |          |   /   |
        +-------+          |          +-------+
                           |
  +y (left) <--------------o base_link
                            (+z out of the page,
                             positive yaw is CCW)
        +-------+                     +-------+
        |   /   |                     |   \   |
        +-------+                     +-------+
     RL (-lx, +ly)                   RR (-lx, -ly)

     wheel centres are 2*lx = 0.200 m apart front to back
     and 2*ly = 0.200 m apart left to right
```

Seen from above, the upper rollers on FL run from front-left to rear-right (`\`), and all four sets point toward the centre of the robot, forming an X. FL and RR carry `\` rollers, and FR and RL carry `/` rollers.

**The roller that touches the floor is the mirror image.** The kinematics depends on the roller in contact with the ground, not the one on top. Turning a wheel half a revolution about its axle (the $`y`$ axis) carries the top roller to the bottom. That rotation reverses the $`x`$ component of the roller's direction and keeps the $`y`$ component, so a `\` on top becomes a `/` underneath, seen from the same viewpoint above:

| Wheel | Upper roller, top view | Contact roller, top view | Contact roller axis $`\mathbf{a}_i`$ |
|---|---|---|---|
| FL | `\` | `/` | $`(1, -1)/\sqrt{2}`$ |
| FR | `/` | `\` | $`(1, 1)/\sqrt{2}`$ |
| RL | `/` | `\` | $`(1, 1)/\sqrt{2}`$ |
| RR | `\` | `/` | $`(1, -1)/\sqrt{2}`$ |

On the page, $`(1, -1)`$ means forward and to the right, which is up and to the right, a `/`. Any drawing of mecanum rollers must say which view it uses: mixing the two flips the sign of every $`v_y`$ and $`\omega_z`$ term.

## 4. One mecanum wheel

A mecanum wheel carries a ring of free-spinning rollers around its rim, each mounted at 45 degrees to the wheel's axle. At any instant, one roller touches the floor.

**Free direction and drive direction.** The roller in contact can spin about its own axis $`\mathbf{a}_i`$. Spinning lets the contact point move freely at right angles to $`\mathbf{a}_i`$, so the wheel cannot push in that direction. Along $`\mathbf{a}_i`$ the roller cannot spin, so it behaves like part of a rigid wheel. The wheel therefore transmits drive only along the roller axis.

**The no-slip constraint.** Assume the roller does not skid on the floor: the material point of the roller touching the floor has zero velocity. That point's velocity is the sum of three parts:

1. The velocity of the robot body at the contact point, $`\mathbf{v}_i = (v_{ix}, v_{iy})`$. The contact point is directly below the wheel centre, so for planar motion this is also the wheel centre's horizontal velocity.
2. The wheel's own spin. A forward roll (positive $`\omega_i`$) moves the bottom of the wheel backward relative to its centre, at speed $`r\omega_i`$: the contribution is $`(-r\omega_i, 0)`$.
3. The roller's spin, which can be any amount but is always at right angles to $`\mathbf{a}_i`$.

Setting the sum to zero and taking the dot product with $`\mathbf{a}_i = (a_{ix}, a_{iy})`$ removes the unknown roller spin, because it is perpendicular to $`\mathbf{a}_i`$:

```math
\mathbf{v}_i \cdot \mathbf{a}_i - r\,\omega_i\,a_{ix} = 0
\quad\Longrightarrow\quad
r\,\omega_i = \frac{v_{ix}\,a_{ix} + v_{iy}\,a_{iy}}{a_{ix}}
```

In words: the wheel must supply the component of the contact-point velocity that lies along the roller axis.

**The two 45-degree cases.** With $`\mathbf{a}_i = (1, -1)/\sqrt{2}`$ (FL and RR), $`a_{iy}/a_{ix} = -1`$. With $`\mathbf{a}_i = (1, 1)/\sqrt{2}`$ (FR and RL), $`a_{iy}/a_{ix} = +1`$. So:

```math
\begin{aligned}
\text{FL, RR:}\quad r\,\omega_i &= v_{ix} - v_{iy} \\
\text{FR, RL:}\quad r\,\omega_i &= v_{ix} + v_{iy}
\end{aligned}
```

Worked example: suppose the body velocity at the FL contact point is $`\mathbf{v}_{FL} = (0.17, 0.13)`$ m/s (this value comes from section 5). Then $`r\omega_{FL} = 0.17 - 0.13 = 0.04`$ m/s, and $`\omega_{FL} = 0.04 / 0.0483 = 0.8282`$ rad/s.

## 5. Body motion to contact-point velocity

The robot is a rigid body moving in the plane with linear velocity $`(v_x, v_y)`$ at `base_link` and yaw rate $`\omega_z`$. The velocity of any body point at position $`\mathbf{r}_i = (x_i, y_i)`$ is the linear velocity plus the rotational part $`\boldsymbol{\omega}\times\mathbf{r}_i`$, with $`\boldsymbol{\omega} = (0, 0, \omega_z)`$:

```math
\mathbf{v}_i = \begin{pmatrix} v_x \\ v_y \end{pmatrix}
+ \omega_z \begin{pmatrix} -y_i \\ x_i \end{pmatrix}
= \begin{pmatrix} v_x - \omega_z\,y_i \\ v_y + \omega_z\,x_i \end{pmatrix}
```

Substituting each wheel's position:

| Wheel | $`(x_i, y_i)`$ | $`v_{ix}`$ | $`v_{iy}`$ |
|---|---|---|---|
| FL | $`(+l_x, +l_y)`$ | $`v_x - \omega_z l_y`$ | $`v_y + \omega_z l_x`$ |
| FR | $`(+l_x, -l_y)`$ | $`v_x + \omega_z l_y`$ | $`v_y + \omega_z l_x`$ |
| RL | $`(-l_x, +l_y)`$ | $`v_x - \omega_z l_y`$ | $`v_y - \omega_z l_x`$ |
| RR | $`(-l_x, -l_y)`$ | $`v_x + \omega_z l_y`$ | $`v_y - \omega_z l_x`$ |

The rotation term makes sense physically: turning CCW moves the right-hand wheels forward and the left-hand wheels backward, and moves the front wheels left and the rear wheels right.

Worked example: for $`v_x = 0.2`$ m/s, $`v_y = 0.1`$ m/s and $`\omega_z = 0.3`$ rad/s:

| Wheel | $`v_{ix}`$ (m/s) | $`v_{iy}`$ (m/s) |
|---|---|---|
| FL | 0.17 | 0.13 |
| FR | 0.23 | 0.13 |
| RL | 0.17 | 0.07 |
| RR | 0.23 | 0.07 |

## 6. Inverse kinematics step by step

Combine the per-wheel rule from section 4 with the contact velocities from section 5, one row at a time.

**FL** (rule $`r\omega = v_{ix} - v_{iy}`$):

```math
r\,\omega_{FL} = (v_x - \omega_z l_y) - (v_y + \omega_z l_x) = v_x - v_y - (l_x + l_y)\,\omega_z = v_x - v_y - L\,\omega_z
```

**FR** (rule $`r\omega = v_{ix} + v_{iy}`$):

```math
r\,\omega_{FR} = (v_x + \omega_z l_y) + (v_y + \omega_z l_x) = v_x + v_y + L\,\omega_z
```

**RL** (rule $`r\omega = v_{ix} + v_{iy}`$):

```math
r\,\omega_{RL} = (v_x - \omega_z l_y) + (v_y - \omega_z l_x) = v_x + v_y - L\,\omega_z
```

**RR** (rule $`r\omega = v_{ix} - v_{iy}`$):

```math
r\,\omega_{RR} = (v_x + \omega_z l_y) - (v_y - \omega_z l_x) = v_x - v_y + L\,\omega_z
```

These four rows are exactly the locked equations in the Quick reference and in `mecanum_kinematics.py`. Notice that $`l_x`$ and $`l_y`$ only ever appear as their sum $`L`$: with 45-degree rollers, a wheel's leverage on yaw is the same whether it sits far forward or far out to the side.

In matrix form, $`\boldsymbol{\omega} = J\boldsymbol{\xi}`$:

```math
\begin{pmatrix} \omega_{FL} \\ \omega_{FR} \\ \omega_{RL} \\ \omega_{RR} \end{pmatrix}
= \frac{1}{r}
\begin{pmatrix}
1 & -1 & -L \\
1 & 1 & L \\
1 & 1 & -L \\
1 & -1 & L
\end{pmatrix}
\begin{pmatrix} v_x \\ v_y \\ \omega_z \end{pmatrix}
```

With $`r = 0.0483`$ m and $`L = 0.2`$ m, $`1/r = 20.703934`$ and $`L/r = 4.140787`$, so numerically:

```math
J = \begin{pmatrix}
20.703934 & -20.703934 & -4.140787 \\
20.703934 & 20.703934 & 4.140787 \\
20.703934 & 20.703934 & -4.140787 \\
20.703934 & -20.703934 & 4.140787
\end{pmatrix}
```

**Each column is one pure motion.** Column 1 is the wheel pattern for pure forward motion, column 2 for pure left strafe and column 3 for pure CCW rotation. Any command is a weighted sum of the three:

| Motion | FL | FR | RL | RR |
|---|---|---|---|---|
| Forward ($`v_x > 0`$) | + | + | + | + |
| Strafe left ($`v_y > 0`$) | - | + | + | - |
| Rotate CCW ($`\omega_z > 0`$) | - | + | - | + |

Strafing left works because the FL and RR wheels run backward while FR and RL run forward: the forward components cancel, and the sideways components pushed through the rollers add up.

## 7. Forward kinematics

Odometry needs the reverse: from four measured wheel speeds back to three body velocities. That is four equations in three unknowns. Real measurements never satisfy all four exactly, so we choose the twist that fits them best in the least-squares sense:

```math
\boldsymbol{\xi} = \arg\min_{\boldsymbol{\xi}} \left\lVert J\boldsymbol{\xi} - \boldsymbol{\omega} \right\rVert^2
\quad\Longrightarrow\quad
\boldsymbol{\xi} = J^{+}\boldsymbol{\omega},
\qquad
J^{+} = \left(J^{T}J\right)^{-1}J^{T}
```

$`J^{+}`$ is the Moore-Penrose pseudoinverse. Normally $`(J^{T}J)^{-1}`$ is the hard part, but here it is trivial. The three columns of $`J`$ are orthogonal to one another (for example, column 1 dotted with column 2 gives $`(1 - 1 + 1 - 1)/r^2 = 0`$), so $`J^{T}J`$ is diagonal:

```math
J^{T}J = \frac{1}{r^2}
\begin{pmatrix} 4 & 0 & 0 \\ 0 & 4 & 0 \\ 0 & 0 & 4L^2 \end{pmatrix}
= \begin{pmatrix} 1714.61149 & 0 & 0 \\ 0 & 1714.61149 & 0 \\ 0 & 0 & 68.58446 \end{pmatrix}
```

Inverting a diagonal matrix just inverts each entry, which gives:

```math
J^{+} = \frac{r}{4}
\begin{pmatrix}
1 & 1 & 1 & 1 \\
-1 & 1 & 1 & -1 \\
-\tfrac{1}{L} & \tfrac{1}{L} & -\tfrac{1}{L} & \tfrac{1}{L}
\end{pmatrix}
```

Each row of $`J^{+}`$ is a column of $`J`$ (in units of $`1/r`$), rescaled. Written out:

```math
\begin{aligned}
v_x &= \frac{r}{4}\left(\omega_{FL} + \omega_{FR} + \omega_{RL} + \omega_{RR}\right) \\
v_y &= \frac{r}{4}\left(-\omega_{FL} + \omega_{FR} + \omega_{RL} - \omega_{RR}\right) \\
\omega_z &= \frac{r}{4L}\left(-\omega_{FL} + \omega_{FR} - \omega_{RL} + \omega_{RR}\right)
\end{aligned}
```

With this robot's values, $`r/4 = 0.012075`$ m and $`r/(4L) = 0.060375`$. Computing $`J^{+}J`$ numerically gives the 3x3 identity, with the largest entry error $`8.9 \times 10^{-16}`$ (floating-point rounding). These three equations are exactly what `MecanumOdometry.update` computes, term for term.

Worked example: the wheel speeds $`(0.8282, 7.4534, 4.9689, 3.3126)`$ rad/s from section 9 give back $`v_x = 0.2`$ m/s, $`v_y = 0.1`$ m/s and $`\omega_z = 0.3`$ rad/s.

## 8. The redundant fourth wheel

Three numbers describe planar motion, but there are four wheels, so one combination of wheel speeds carries no information about the body's motion. It is the left null space of $`J`$: the vector $`\mathbf{n}`$ with $`\mathbf{n}^{T}J = \mathbf{0}`$.

```math
\mathbf{n} = (1, 1, -1, -1)^{T}
```

Check it against each column: $`1 + 1 - 1 - 1 = 0`$, $`-1 + 1 - 1 + 1 = 0`$ and $`-L + L + L - L = 0`$. So for any wheel speeds produced by ideal rolling, $`\boldsymbol{\omega} = J\boldsymbol{\xi}`$:

```math
e = \mathbf{n}^{T}\boldsymbol{\omega} = \omega_{FL} + \omega_{FR} - \omega_{RL} - \omega_{RR} = 0
```

In words: the front pair's summed speed must equal the rear pair's, because both sums equal $`2v_x/r`$.

**A consistency residual.** On a real robot, slip, a lifted wheel or a sensor fault makes $`e`$ non-zero. Forward kinematics silently averages that inconsistency away: $`JJ^{+} = I - \mathbf{n}\mathbf{n}^{T}/4`$, which is the projection that removes exactly the $`\mathbf{n}`$ component before the twist is computed. The residual $`e`$ is therefore a free slip and consistency indicator. **It is not implemented in this repository.** It is listed as a possible future diagnostic (section 16).

Two examples of its size:

- On the bench stand (section 14), the E4 wheel means give $`e = 0.0176`$, $`-0.0183`$ and $`0.0124`$ rad/s for forward, strafe and rotate. With the wheels in the air nothing couples them through the floor, so this only measures how closely four independent PI loops tracked the same target. It is not slip.
- In the saturation example of section 10, one wheel stuck at its ceiling gives $`e = -3.98`$ rad/s: the four wheels are asking for motions that no rigid body can make.

## 9. Worked examples

All values use $`r = 0.0483`$ m and $`L = 0.2`$ m. The common magnitude $`0.1 / 0.0483 = 2.0704`$ rad/s appears often.

| Command $`(v_x, v_y, \omega_z)`$ | FL | FR | RL | RR |
|---|---|---|---|---|
| Forward (0.1, 0, 0) | 2.0704 | 2.0704 | 2.0704 | 2.0704 |
| Rotate CCW (0, 0, 0.5) | -2.0704 | 2.0704 | -2.0704 | 2.0704 |
| Strafe left (0, 0.1, 0) | -2.0704 | 2.0704 | 2.0704 | -2.0704 |
| Combined (0.2, 0.1, 0.3) | 0.8282 | 7.4534 | 4.9689 | 3.3126 |

(Wheel speeds in rad/s.)

**Why rotation matches forward.** In the rotation row each wheel needs $`L\omega_z / r`$. With $`\omega_z = 0.5`$ rad/s, $`L\omega_z = 0.2 \times 0.5 = 0.1`$ m/s, the same as the forward speed, so the magnitude is again 2.0704 rad/s. These three single-axis commands (0.1 m/s forward, 0.1 m/s left, 0.5 rad/s CCW) are the ones used in the E4 hardware test, which is why every wheel there was expected to read 2.0704 rad/s (section 14).

**Round trip.** Feeding the combined row (0.8282, 7.4534, 4.9689, 3.3126) through the forward kinematics of section 7 returns $`(0.2, 0.1, 0.3)`$ exactly, with residual $`e = 0`$. The same holds for the other three rows.

**The hand-spin commit values.** Commit `1ce7dc7` records about 20.7 rad/s on all four wheels for forward motion and about 4.14 rad/s per wheel for CCW rotation. Inverting the kinematics: $`20.7 \times 0.0483 = 0.99981`$ m/s and $`4.14 \times 0.0483 / 0.2 = 0.99981`$ rad/s. So they correspond to a command of 1.0 m/s forward and 1.0 rad/s CCW, for which the inverse kinematics gives exactly 20.703934 and 4.140787 rad/s. Note that 20.7 rad/s is above the 12.58 rad/s that the firmware can currently reach (section 10), so that check confirmed signs and magnitudes, not a reachable wheel speed.

## 10. Limits and saturation

**Three speed limits apply, and only the lowest bites today.**

| Limit | Wheel speed (rad/s) | Rim speed (m/s) | Where it comes from |
|---|---|---|---|
| Motor no-load speed | 41.89 (400 RPM) | 2.02 | Motor spec, quoted in the comments of `firmware/.../main.c` (`DUTY_PER_RAD_S`, `MAX_CMD_RAD_S`) |
| Software clip | 41.9 | 2.02 | `max_wheel_speed` in `mecanum_kinematics.yaml` and `nucleo_bridge.yaml`. The firmware rejects a whole `C` line above 42 (`MAX_CMD_RAD_S`). |
| Development duty ceiling | about 12.58 (bench 12.1 to 12.7) | about 0.61 (0.58 to 0.61) | `DUTY_CEILING` 300 of 999. Feedforward alone saturates at 300 / 23.85 = 12.58 rad/s. |

400 RPM is $`400 \times 2\pi / 60 = 41.89`$ rad/s, or $`41.89 \times 0.0483 = 2.02`$ m/s at the rim. That is a no-load upper bound, not a usable speed. The ceiling that actually limits the robot today is the duty ceiling: with the duty pinned at 300, the bench measured top speeds of 12.1 to 12.7 rad/s ([PI control bench session](../../firmware/stm32/nucleo_f446re/bench/2026-10-19_pi_control/)). Above that, the wheel's integral term pegs at its clamp, and nothing reports the saturation to the Pi. At 12.58 rad/s, pure forward motion tops out at about 0.61 m/s and pure rotation at $`12.58 \times 0.0483 / 0.2 = 3.04`$ rad/s.

**What the code does: per-wheel clipping.** `mecanum_kinematics` clips each wheel to $`\pm 41.9`$ rad/s on its own (`_clamp`), and `nucleo_bridge` clips each wheel to the same limit again in `ramp_toward`. No code scales the four wheels together. The firmware's duty ceiling is also applied to each wheel separately (`wheel_duty`).

**Why per-wheel clipping bends the motion.** Inverse kinematics produces a consistent set of four speeds. Change one, and the set no longer describes any rigid-body motion. Take a realistic command, $`(v_x, v_y, \omega_z) = (0.5, 0.2, 0.5)`$:

| | FL | FR | RL | RR |
|---|---|---|---|---|
| Commanded (rad/s) | 4.1408 | 16.5631 | 12.4224 | 8.2816 |
| FR held at the ceiling (rad/s) | 4.1408 | 12.5786 | 12.4224 | 8.2816 |
| Scaled by 0.7594 (rad/s) | 3.1447 | 12.5786 | 9.4340 | 6.2893 |

Only FR exceeds 12.58 rad/s. Assume FR holds at 12.5786 rad/s while the others reach their targets. The forward kinematics of those four speeds (the least-squares body motion, which is also what odometry would report) is:

| | $`v_x`$ (m/s) | $`v_y`$ (m/s) | $`\omega_z`$ (rad/s) | Heading of travel | Speed (m/s) |
|---|---|---|---|---|---|
| Commanded | 0.5 | 0.2 | 0.5 | 21.80 deg | 0.5385 |
| FR clipped | 0.4519 | 0.1519 | 0.2594 | 18.58 deg | 0.4767 |
| All four scaled | 0.3797 | 0.1519 | 0.3797 | 21.80 deg | 0.4090 |

Here "heading of travel" is $`\operatorname{atan2}(v_y, v_x)`$ in the body frame. Clipping one wheel swings the direction of travel by 3.22 degrees and nearly halves the turn rate (48.1% lower). The residual is $`e = -3.98`$ rad/s, so on the floor the mismatch must be absorbed by slip, and the real motion is not guaranteed to match this least-squares estimate.

**The direction-preserving alternative (not implemented).** Divide all four wheels by the same factor $`k = \omega_{\max} / \max_i |\omega_i| = 12.5786 / 16.5631 = 0.7594`$. Because the kinematics is linear, $`J(k\boldsymbol{\xi}) = k\,J\boldsymbol{\xi}`$: every component of the twist shrinks by the same 0.7594, so the robot follows the commanded path more slowly. The last row of the table shows this. This scaling is **not implemented** in this repository. Using it would also require the Pi to know the real 12.58 rad/s limit rather than 41.9.

**Two more host-side shapers.** `nucleo_bridge` changes each wheel by at most `max_accel` x `heartbeat_period` = 20 rad/s² x 0.1 s = 2.0 rad/s per `C` line, so going from 0 to 2.0704 rad/s takes two lines, about 0.2 s. Like the clip, this ramp acts on each wheel separately, so during a ramp the wheels can briefly be inconsistent. The bridge also replaces any command older than 0.5 s (`cmd_timeout`) with zeros, which is how a stopped `/cmd_vel` publisher brings the wheels to rest.

## 11. Encoder counts to wheel speed

Each motor has an 11 pulse-per-revolution Hall encoder on the motor shaft. Counting every edge of both channels (quadrature x4) and dividing through the 21.3:1 gearbox gives $`N = 11 \times 4 \times 21.3 = 937.2`$ counts per wheel revolution.

Every $`T_s = 0.02`$ s, the TIM6 interrupt reads all four encoder counters, takes the change $`\Delta c`$ since the previous tick and converts it:

```math
\omega_i = \text{DIR}_i \cdot \Delta c_i \cdot \frac{2\pi}{N\,T_s}
```

**Resolution.** One count per tick is

```math
\frac{2\pi}{937.2 \times 0.02} = 0.33521 \ \text{rad/s},
\qquad
0.33521 \times 0.0483 = 0.016191 \ \text{m/s at the rim}
```

and one count of travel is $`2\pi r / N = 0.32381`$ mm at the rim.

**Quantisation.** A single reading can only be a whole number of counts times 0.33521 rad/s. At the E4 speed of 2.0704 rad/s, a wheel turns 6.1764 counts per tick, so each reading is either 6 counts (2.0113 rad/s) or 7 counts (2.3465 rad/s), and only the average lands on 2.07. This is exactly what the [E4 bench session](../../ros2_ws/bench/2026-11-18_hardware_launch/#results) saw: single readings jumping between about 2.01 and 2.35 rad/s, while the means stayed within 1% of 2.0704. The relative error is worst at low speed, where one count is a large fraction of the reading. Through forward kinematics, one count on one wheel moves $`v_x`$ by $`0.012075 \times 0.33521 = 0.0040477`$ m/s and $`\omega_z`$ by $`0.060375 \times 0.33521 = 0.020238`$ rad/s. The single-reading scatter reported in that session (up to 0.016 m/s and 0.061 rad/s) is about 4 and 3 counts' worth respectively.

**Making forward positive on every wheel.** The left motors are mounted mirror-image to the right ones, so rolling the robot forward turns the left encoders backward. The firmware corrects this per wheel with sign constants, bench-measured on a forward roll:

| | FL | FR | RL | RR |
|---|---|---|---|---|
| Raw count on a forward roll | - | + | - | + |
| `DIR_` constant | -1 | +1 | -1 | +1 |
| Reported speed | + | + | + | + |

The same convention is used for the targets and the PWM duty, so the PI loop, the serial protocol and all ROS 2 code agree: positive means forward roll. In ROS 2 this matches the URDF wheel joints, whose axis is $`+y`$. By the right-hand rule, positive rotation about $`+y`$ rolls a wheel forward.

**The serial lines.** The Pi sends `C,<fl>,<fr>,<rl>,<rr>` (targets in rad/s, written with 3 decimals) every 0.1 s. The firmware sends `V,<fl>,<fr>,<rl>,<rr>` (measured speeds in rad/s, format `%+7.2f`) every 20 ms. The two-decimal format (0.01 rad/s) is far finer than the 0.33521 rad/s count step, so it adds no meaningful error.

**Clock note.** The Nucleo runs on its internal HSI oscillator, which is about 1.2 to 1.3% fast, so its 0.02 s tick is slightly shorter in real time. A reported speed is counts per board tick, so in real time it is low by about the same fraction. Odometry integrates those speeds against the Pi's clock, so it would under-report distance by roughly that amount. This follows from the known clock error but has not been measured.

## 12. Odometry

`mecanum_odometry` stores the latest `/wheel_speeds` message and, on a 50 Hz timer, does three things.

**Step 1: forward kinematics.** The three equations of section 7 give $`(v_x, v_y, \omega_z)`$ in the body frame.

**Step 2: rotate into the world frame.** The body is at heading $`\theta`$ in `odom`, so its velocity in `odom` is the body velocity rotated by $`\theta`$:

```math
\begin{pmatrix} \dot{x} \\ \dot{y} \end{pmatrix}
=
\begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix}
\begin{pmatrix} v_x \\ v_y \end{pmatrix},
\qquad \dot{\theta} = \omega_z
```

**Step 3: integrate (forward Euler).** The node uses explicit forward Euler, with the heading from the start of the step held constant over the step:

```math
\begin{aligned}
x &\leftarrow x + \left(v_x\cos\theta - v_y\sin\theta\right)\Delta t \\
y &\leftarrow y + \left(v_x\sin\theta + v_y\cos\theta\right)\Delta t \\
\theta &\leftarrow \theta + \omega_z\,\Delta t
\end{aligned}
```

$`\Delta t`$ is measured on the Pi clock between timer callbacks (nominally 0.02 s), not assumed. The first tick only records the time.

**Worked example.** Start at the origin with the combined command $`(0.2, 0.1, 0.3)`$, so the wheels read (0.8282, 7.4534, 4.9689, 3.3126) rad/s and forward kinematics returns $`(0.2, 0.1, 0.3)`$. With $`\Delta t = 0.02`$ s:

| Step | Euler $`x`$ (m) | Euler $`y`$ (m) | $`\theta`$ (rad) | Exact arc $`x`$ (m) | Exact arc $`y`$ (m) |
|---|---|---|---|---|---|
| 1 | 0.0040000 | 0.0020000 | 0.006 | 0.0039940 | 0.0020120 |
| 2 | 0.0079879 | 0.0040240 | 0.012 | 0.0079758 | 0.0040479 |
| 3 | 0.0119636 | 0.0060718 | 0.018 | 0.0119454 | 0.0061077 |

Step 1 in detail: $`\theta = 0`$, so $`x = 0.2 \times 0.02 = 0.004`$ m, $`y = 0.1 \times 0.02 = 0.002`$ m and $`\theta = 0.3 \times 0.02 = 0.006`$ rad.

**The exact arc and the Euler error.** For a constant twist the robot follows a circle, and the exact pose after time $`t`$ (starting from the origin, $`\omega_z \neq 0`$) is:

```math
\theta = \omega_z t,
\qquad
x = \frac{v_x\sin\theta + v_y(\cos\theta - 1)}{\omega_z},
\qquad
y = \frac{v_x(1 - \cos\theta) + v_y\sin\theta}{\omega_z}
```

Euler uses the heading at the start of each step, so it lags the true heading by up to $`\omega_z\Delta t`$ within a step. Each step's position error is about $`|\mathbf{v}|\,\omega_z\Delta t^2/2 = 1.34 \times 10^{-5}`$ m here. For a constant twist these errors do not grow without bound: the Euler points lie on a circle of almost exactly the same radius, slightly offset from the true one, so the gap rises and falls over each turn. Over one full turn ($`2\pi / 0.3 = 20.94`$ s, on a 0.745 m radius) the largest gap between the Euler and exact positions is 4.47 mm, which equals $`|\mathbf{v}|\Delta t`$. After 1 s it is 0.67 mm, after 10 s it is 4.46 mm, and after the full turn the two paths meet again (0.003 mm apart). An exact-arc update would remove even this, but it is tiny next to the real error sources below.

**Yaw is not wrapped.** $`\theta`$ keeps growing past $`\pm\pi`$; the node never wraps it. That is safe, because the planar quaternion is built from half the angle:

```math
q_x = 0,\quad q_y = 0,\quad q_z = \sin\frac{\theta}{2},\quad q_w = \cos\frac{\theta}{2}
```

It always has unit length, $`\sin^2 + \cos^2 = 1`$. Adding $`2\pi`$ to $`\theta`$ negates both $`q_z`$ and $`q_w`$, and $`\mathbf{q}`$ and $`-\mathbf{q}`$ describe the same rotation. For example, $`\theta = 7.0`$ rad gives $`(q_z, q_w) = (-0.35078, -0.93646)`$, and $`\theta = 7.0 - 2\pi = 0.71681`$ rad gives $`(0.35078, 0.93646)`$. After the three steps above, $`\theta = 0.018`$ rad gives $`q_z = 0.0089999`$ and $`q_w = 0.99996`$.

**What is published.** The same pose goes out on `/odom` (`nav_msgs/Odometry`, frame `odom`, child `base_link`, twist in the body frame) and, on the real robot, as the `odom` to `base_link` TF, with one shared timestamp. The covariance fields are left at zero.

**Why odometry drifts.** Odometry integrates velocity, so every velocity error turns into a position error that never decays, and a heading error rotates all later motion. The sources on a mecanum robot include roller slip (especially when strafing), encoder quantisation, the small gaps between rollers (the contact jumps from roller to roller, so the effective radius ripples), uneven floors and uneven wheel loads, and radius error. That is why a later phase fuses the IMU (and later the lidar) with wheel odometry through an EKF: stage R7 in the [README roadmap](../../README.md), `robot_localization`, planned.

## 13. Equations to code

Line numbers refer to commit `54d0fd9`. They will drift as the code changes, so the file and function names are the stable reference.

| Equation or step | File | Function or symbol | Lines at `54d0fd9` |
|---|---|---|---|
| Parameters $`r, l_x, l_y`$, $`L = l_x + l_y`$, clip limit | [`mecanum_kinematics.py`](../../ros2_ws/src/mecanum_control/mecanum_control/mecanum_kinematics.py) | `MecanumKinematics.__init__` | 13-25 |
| Inverse kinematics (4 rows of $`J`$) | `mecanum_kinematics.py` | `MecanumKinematics.cmd_vel_callback` | 48-51 |
| Per-wheel clip to $`\pm 41.9`$ rad/s | `mecanum_kinematics.py` | `MecanumKinematics._clamp` | 67-73 |
| Geometry values for both nodes | [`mecanum_kinematics.yaml`](../../ros2_ws/src/mecanum_bringup/config/mecanum_kinematics.yaml) | `mecanum_kinematics`, `mecanum_odometry` blocks | 1-15 |
| Forward kinematics ($`J^{+}`$) | [`mecanum_odometry.py`](../../ros2_ws/src/mecanum_control/mecanum_control/mecanum_odometry.py) | `MecanumOdometry.update` | 96-98 |
| Body to world rotation | `mecanum_odometry.py` | `MecanumOdometry.update` | 101-104 |
| Forward Euler integration, measured $`\Delta t`$ | `mecanum_odometry.py` | `MecanumOdometry.update` | 84-93, 107-109 |
| Yaw quaternion | `mecanum_odometry.py` | `publish_odometry`, `publish_tf` | 127-130, 148-151 |
| Ramp (2.0 rad/s per line) and clip | [`nucleo_bridge.py`](../../ros2_ws/src/mecanum_control/mecanum_control/nucleo_bridge.py) | `ramp_toward` | 89-97 |
| Stale-command zeroing (0.5 s) | `nucleo_bridge.py` | `fresh_goal` | 82-86 |
| `C` line out | `nucleo_bridge.py` | `NucleoBridge.send_heartbeat` | 262-267 |
| `V` line to `/wheel_speeds` and `/joint_states` | `nucleo_bridge.py` | `NucleoBridge.publish_measured` | 288-304 |
| Joint angle $`\leftarrow`$ angle $`+ \omega T_s`$ | `nucleo_bridge.py` | `integrate_angles` | 100-104 |
| Bridge limits | [`nucleo_bridge.yaml`](../../ros2_ws/src/mecanum_bringup/config/nucleo_bridge.yaml) | `max_accel`, `cmd_timeout`, `max_wheel_speed` | 18-28 |
| Sim: `/joint_states` to `/wheel_speeds` | [`joint_state_adapter.py`](../../ros2_ws/src/mecanum_control/mecanum_control/joint_state_adapter.py) | `JointStateAdapter.on_joint_states` | 35-53 |
| $`N`$, $`T_s`$, $`2\pi`$ | [`main.c`](../../firmware/stm32/nucleo_f446re/mecanum_drive/Core/Src/main.c) | `COUNTS_PER_REV`, `TICK_SECONDS`, `TWO_PI` | 37-41 |
| `DIR_` sign constants | `main.c` | `DIR_FL`, `DIR_FR`, `DIR_RL`, `DIR_RR` | 77-85 |
| Counts to rad/s | `main.c` | `HAL_TIM_PeriodElapsedCallback` | 1066-1076 |
| `V` line format | `main.c` | `main` loop | 344-346 |
| Duty ceiling (12.58 rad/s limit) | `main.c` | `DUTY_CEILING`, `DUTY_PER_RAD_S`, `wheel_duty` | 48, 52, 1015-1018 |
| `C` line parse, 42 rad/s rejection | `main.c` | `parse_command` | 1137-1189 |
| Wheel joints, $`l_x, l_y`$, radius | [`mecanum_robot.urdf.xacro`](../../ros2_ws/src/mecanum_description/urdf/mecanum_robot.urdf.xacro) | `mecanum_wheel` macro, properties | 47-50, 106-132 |
| Gazebo MecanumDrive plugin | [`mecanum_robot.gazebo.xacro`](../../ros2_ws/src/mecanum_description/urdf/mecanum_robot.gazebo.xacro) | `gz::sim::systems::MecanumDrive` | 10-32 |

**Hardware data flow** (started by [`hardware.launch.py`](../../ros2_ws/src/mecanum_bringup/launch/hardware.launch.py), which renames the kinematics output to `/wheel_speeds_cmd` so that `/wheel_speeds` carries only measured speeds):

```mermaid
flowchart LR
  CMD["/cmd_vel"] --> KIN["mecanum_kinematics<br/>inverse kinematics, clip"]
  KIN -->|"/wheel_speeds_cmd"| BR["nucleo_bridge<br/>ramp, stale zeroing"]
  BR -->|"C line, every 0.1 s"| FW["Nucleo firmware<br/>per-wheel PI at 50 Hz"]
  FW --> MOT["4 motors"]
  ENC["4 encoders"] --> FW
  FW -->|"V line, every 20 ms"| BR
  BR -->|"/wheel_speeds"| ODO["mecanum_odometry<br/>forward kinematics, Euler"]
  BR -->|"/joint_states"| RSP["robot_state_publisher"]
  ODO --> OUT["/odom and odom to base_link TF"]
```

**Simulation path** (Gazebo plugin with [`sim_compare.launch.py`](../../ros2_ws/src/mecanum_bringup/launch/sim_compare.launch.py)). In simulation the MecanumDrive plugin does its own inverse kinematics from `/cmd_vel` and publishes its own `/odom` and TF. The project's odometry node runs beside it in comparison mode, publishing on `/odom_computed` without TF:

```mermaid
flowchart LR
  CMD["/cmd_vel"] --> PLG["Gazebo MecanumDrive plugin"]
  PLG --> POD["/odom and odom to base_link TF<br/>(the plugin's own odometry)"]
  PLG -->|"/joint_states"| ADP["joint_state_adapter"]
  ADP -->|"/wheel_speeds"| ODO["mecanum_odometry<br/>(same node as hardware)"]
  ODO --> OUT["/odom_computed, no TF"]
```

## 14. Validation

**1. Hand-spin sign test (commit `1ce7dc7`).** The commit message records that the sign matrix (FL and RR rollers `\`, FR and RL rollers `/`) was locked from a physical hand-spin test on the robot. It was then validated live in the three pure motions: forward with all four wheels equal and positive (about 20.7 rad/s), left strafe with FL and RR negative and FR and RL positive, and CCW yaw with the left wheels negative and the right wheels positive (about 4.14 rad/s). As section 9 shows, those magnitudes are what the inverse kinematics gives for 1.0 m/s and 1.0 rad/s. Since 20.7 rad/s is above the current 12.58 rad/s ceiling, this check established the signs, not a reachable speed. The commit records no further detail of the test.

**2. Gazebo comparison.** The [README](../../README.md) records (stage R4) that the kinematics and odometry were validated against the Gazebo simulator to 9 significant figures. The raw comparison data is not committed in this repository.

**3. Why the plugin's own odometry could not catch a sign error.** The MecanumDrive plugin uses one sign convention both to turn `/cmd_vel` into wheel speeds and to turn wheel speeds back into `/odom`. If that convention disagreed with the robot's rollers, the error would cancel in the round trip: `/odom` would still equal `/cmd_vel`. So body-level odometry from the plugin proves nothing about wheel signs. The per-wheel velocities on `/joint_states`, fed through `joint_state_adapter` into the project's own `mecanum_odometry`, give an independent check. The comment in `mecanum_robot.gazebo.xacro` records the same reasoning.

**4. E4 on the real hardware (wheels up).** On 2026-11-18 the full `hardware.launch.py` stack was commanded at 0.1 m/s forward, 0.1 m/s left and 0.5 rad/s CCW, **with the robot on its stand and all four wheels off the ground** ([bench write-up](../../ros2_ws/bench/2026-11-18_hardware_launch/)). Means from the unfilmed run at 17:51 (`run_1751`), in rad/s:

| Motion | Expected | FL | FR | RL | RR | `/odom` mean |
|---|---|---|---|---|---|---|
| Forward | + + + +, 2.0704 | +2.0816 | +2.0736 | +2.0668 | +2.0708 | $`v_x`$ 0.10009 m/s |
| Strafe left | - + + -, 2.0704 | -2.0773 | +2.0505 | +2.0688 | -2.0773 | $`v_y`$ 0.09998 m/s |
| Rotate CCW | - + - +, 2.0704 | -2.0705 | +2.0689 | -2.0824 | +2.0684 | $`\omega_z`$ 0.50031 rad/s |

All three sign patterns match the table in section 6. Every wheel mean is within 0.02 rad/s of 2.0704 (the largest deviation is 0.0199 rad/s, on strafe FR). Every `/odom` mean is within 0.1% of the command. Putting these wheel means through the forward kinematics of section 7 gives $`v_x = 0.10014`$ m/s, $`v_y = 0.09991`$ m/s and $`\omega_z = 0.50052`$ rad/s on the commanded axes, consistent with the `/odom` means.

**What E4 does and does not show.** With the wheels in the air, the rollers carry no load and nothing couples the wheels through the floor. The 0.1% agreement shows that the chain from wheel speed through forward kinematics to `/odom` is consistent and correctly signed. **It does not measure how accurately odometry tracks real motion over a floor. That has not been tested yet.**

An earlier bench session (2026-10-30, [`nucleo_bridge` bench](../../ros2_ws/bench/2026-11-01_nucleo_bridge/)) also drove forward, strafe left, rotate CCW and a diagonal pattern directly through the bridge, and all four matched the sign table.

## 15. Modelling assumptions and limitations

The equations above rest on these assumptions:

- **Rigid body in the plane.** The chassis does not flex, and motion is limited to $`x`$, $`y`$ and yaw.
- **No slip.** Each contact roller rolls without skidding (section 4). Real mecanum wheels do slip, most of all sideways, where the drive force passes through the rollers at 45 degrees. Strafing is usually the least accurate motion.
- **Point contact on ideal rollers.** In reality the contact hands over from one roller to the next. In the gaps the effective radius dips, causing vibration and a ripple in speed and position.
- **Flat floor and equal wheel load.** On an uneven floor or with an unbalanced load, one wheel can lose grip. The redundant fourth wheel (section 8) is exactly what makes this hard to see.
- **One radius for all four wheels.** $`r = 0.0483`$ m for every wheel. The simulation's collision cylinder uses 0.0484 m (section 2).
- **Known wheel issue.** The FR wheel shows a speed wobble that repeats once per wheel revolution, absorbed by the integral term in the PI loop. Its cause (motor, gearbox, coupling or hub) is not yet isolated ([PI control bench session](../../firmware/stm32/nucleo_f446re/bench/2026-10-19_pi_control/)).

## 16. Future work

- Unit tests for the inverse and forward kinematics (for example, that $`J^{+}J = I`$ and that the worked examples in section 9 round-trip). None exist today.
- The slip residual $`e = \omega_{FL} + \omega_{FR} - \omega_{RL} - \omega_{RR}`$ (section 8) as a published diagnostic.
- Proportional wheel-speed scaling against the real 12.58 rad/s limit (section 10), in place of per-wheel clipping.
- A floor test of odometry accuracy, comparing `/odom` with a measured distance and heading.

## 17. References

- [REP-103: Standard Units of Measure and Coordinate Conventions](https://www.ros.org/reps/rep-0103.html).
- [REP-105: Coordinate Frames for Mobile Platforms](https://www.ros.org/reps/rep-0105.html).
- K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017. Chapter 13, "Wheeled Mobile Robots" (kinematic modelling of omnidirectional and mecanum robots, and odometry).
- Gazebo Sim MecanumDrive system: the `gz::sim::systems::MecanumDrive` source, in the [gz-sim repository](https://github.com/gazebosim/gz-sim) under `src/systems/mecanum_drive/`.
