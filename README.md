# Parrot Minidrone Line Follower

My flight controller for the **MathWorks Minidrone Competition** (early 2026). A **Parrot Mambo** minidrone takes off, follows a red line on the floor with its downward-facing camera, turns at the corners, and lands on a circular platform at the end of the track.

The controller is a Simulink model built on top of the official competition kit. Only my own files are in this repository. See [What's not included](#whats-not-included).

---

## Repository contents

```
controller/flightControlSystem.slx   final controller, configured for the Parrot Mambo
src/drone_logic.m                    path-planning code, extracted from the model so it can be read on GitHub
experiments/schema_tz.slx            experiments with a custom motor mixer
experiments/motor_mixer_test.slx     motor mixer test model
logs/droneFlight_2026-03-12.txt      on-board log from a flight on a real Parrot Mambo
```

`src/drone_logic.m` is a copy of the code in the **MATLAB Function** block `drone_logic` (`Control System/Path Planning`) inside `flightControlSystem.slx`. The copy is unchanged; the model is the source of truth.

---

## Path planning: a state machine

`drone_logic` runs every control step. It takes the drone's current position and yaw, plus what image processing found on the red line (centroid, area, perimeter, and points detected ahead, behind, left and right). It outputs position and yaw references for the flight controller. Altitudes are in the NED frame, so `z = -1.1` means 1.1 m above the ground.

| State | Name | What happens |
|---|---|---|
| **0** | Take-off | Climb to **1.1 m**. Switch to state 2 once higher than 1.0 m. |
| **2** | Initial alignment | Hold altitude and move sideways until the red line is found, then center it in the image (within ±10 px). Switch to state 3 when aligned. |
| **3** | Line following | Move forward in small steps along the drone's heading. If the line drifts off-center by more than 5 px, add a **lateral correction** and a small **yaw correction** at the same time. Steps are rotated by the current yaw, so "forward" always follows the drone's nose. |
| **4** | Corner turn | Starts when the line ends ahead and continues to one side. The corner angle comes from the **law of cosines** applied to three detected points: upper, lower, and left/right. The drone yaws by half that angle toward the turn, then goes back to state 3 once enough line is visible ahead again. |
| **5** | Landing | Starts when the red blob is round enough and large enough. The drone descends to `z = 0` in place. |

(State 1, "move toward a blue marker", is left in the code as a comment and is not used.)

### Corner angle

With `A` = lower point, `B` = side point, `C` = upper point, and side lengths `a = |C − B|`, `b = |A − C|`, `c = |A − B|`:

```
angle = acos((c² + b² − a²) / (2·c·b))
```

### Landing detection

The landing platform is a red circle. The line is a long, thin strip. The controller tells them apart by the **circularity** of the red blob:

```
C = 4·π·area / perimeter²
```

`C` is 1 for a perfect circle and close to 0 for a thin line. The drone lands when **`C > 0.8`** and **`area ≥ 900` px**.

### Main parameters

| Parameter | Value | Meaning |
|---|---|---|
| Flight altitude | 1.1 m | Altitude held while following the line |
| `center_x` | 20 px | Target horizontal position of the line in the image |
| `v_forward` | 0.0006 | Forward step per control cycle |
| `v_strafe` | 0.0003 | Lateral correction step while following |
| `v_lateral` | 0.001 | Lateral search step during initial alignment |
| `stop_area` | 900 px | Minimum red-blob area required for landing |
| `prag_iesire` | 450 | Threshold for leaving a corner turn (scaled by the turn angle) |

---

## Real-drone deployment

The model is set up to be deployed to the drone: hardware board **PARROT Mambo**, system target file **`ert.tlc`** (Embedded Coder). It was built with MATLAB / Simulink R2025b.

On **12 March 2026** it ran on a real Parrot Mambo. The log is in [`logs/droneFlight_2026-03-12.txt`](logs/droneFlight_2026-03-12.txt):

- Sensors calibrated, then take-off. Battery at 100% at the start.
- The sonar read about **0.45 m** of altitude during the flight. The camera image was processed in about 84 ms per frame on average.
- After 682 control cycles (**about 3.4 s**), the drone's accelerometer-based **crash detection** stopped the motors.

So the drone took off and hovered briefly on the real hardware, but this flight did not complete the track.

---

## How to use

The same controller, `controller/flightControlSystem.slx`, runs both in simulation and on the real drone. Only the way you run it changes.

### In simulation

1. Install the official **MathWorks Minidrone Competition** kit.
2. Replace the kit's `controller/flightControlSystem.slx` with the one from this repository.
3. Open `MinidroneCompetition.prj`.
4. Run `mainModels/parrotMinidroneCompetition.slx`.

The debug video windows (**Camera fata** / **Camera stanga** / **Camera dreapta**: front, left and right camera views) and the `fprintf` messages from `drone_logic` appear only in simulation.

### On the real drone

1. Install the **[Simulink Support Package for Parrot Minidrones](https://www.mathworks.com/hardware-support/parrot-minidrones.html)** and connect the drone.
2. Open `flightControlSystem.slx`.
3. Use **Deploy / Build**. The model is already configured for the **PARROT Mambo** (`ert.tlc`).

The video viewers and the `fprintf` calls (declared with `coder.extrinsic`) are skipped automatically during code generation, so nothing needs to be removed before deploying.

---

## What's not included

Everything else in the project comes from the **MathWorks Minidrone Competition** kit and is not in this repository: airframe models, sensor and environment libraries, main models, task scripts, support files and utilities. Build output (`work/`, `slprj/`, `.slxc`, `.elf`), autosave files and videos are also left out. Get the kit from MathWorks to run the controller.
