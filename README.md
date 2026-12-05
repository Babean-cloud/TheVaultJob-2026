# The Vault Job: a vision-guided robot arm + two line-following cars

**🥈 2nd place** in *The Vault Job*, the December 2026 robotics challenge of SUTD's
**30.529 Mechanics & Mechanisms** and **30.530 Modelling & Control**
(Master of Technology and Design (MTD), Robotics & Automation).
Team: **Huang Kexiang** & **He Zicheng**

A camera-guided robot arm finds the balls and loads them into a vault. Two small robot cars then tow the vault
through a maze, side by side.

<table>
<tr>
<td width="38%"><img src="media/track_photo.jpg" alt="The race track: black tape maze with red lane-change sections, blue corner squares, the ArUco sheet for the arm and the yellow safehouse"></td>
<td width="62%"><img src="media/arm_camera_balls.jpg" alt="Gripper camera view: ArUco markers outlined in green, three yellow balls outlined in magenta with their positions in mm"><br>
<sub><b>What the arm sees.</b> Green: ArUco markers used to compute the camera pose from this one picture. Magenta: the
balls it found, with each position in the arm's base frame (mm).</sub></td>
</tr>
</table>

| Part | Highlights |
|---|---|
| **Arm** | Finds every ball with the camera: no positions typed in, 7/7 grasps after calibration, scan time 26.7 s → 15.8 s |
| **Cars** | LQR line following; the two cars finish within 0.1 s of each other; lap time 35.7 s → **20.34 s** in one morning |
| **Tools** | A simulator that runs the *unchanged* car firmware, black-box logs on both cars, an offline self-test for the arm |

**Contents:** [The challenge](#the-challenge) · [MiniArm](#miniarm-vision-guided-pick-and-place) ·
[Cars](#cars-two-line-followers-that-must-stay-together) · [Repository layout](#repository-layout) ·
[How we worked](#how-we-worked)

---

## The challenge

*Fast & Furious: The Vault Job* (race day 4 Dec 2026) is a heist story. The track is drawn after the SUTD logo:
the **M-maze** (the "break-in", with the robot arm in its middle) and the **C-maze** (the "getaway", ending at the safehouse).

```mermaid
flowchart LR
    A["Arm finds and picks<br/>3 balls + special object"] --> B["Loads them into the vault<br/>hitched to both cars"]
    B --> C["Bump to start:<br/>music + LEDs on"]
    C --> D["Both cars tow the vault<br/>through the M-maze"]
    D --> E["Red sections:<br/>change lanes"]
    E --> F["C-maze to the safehouse,<br/>bump the wall, stop"]
```

- **The lap clock starts the moment the arm moves.**
- The cars tow the vault *in tandem*. Each car–vault connection is at most **15 cm**, so neither car can get ahead.
- Red tape forces a lane change: inner to outer lane in the M-maze, outer to inner in the C-maze.

<p align="center"><img src="media/track_routes.jpg" width="640" alt="Track diagram with car 1's route in orange and car 2's in pink, blue corner squares numbered"><br>
<sub>The track as we drew it for planning: car 1's route in orange, car 2's in pink, blue corner markers numbered.</sub></p>

<details>
<summary><b>Rules and scoring</b> (per lap; best lap of each 3-minute attempt; final result = average of two attempts)</summary>

| What | Points |
|---|---|
| Pick a ball / place it in the vault | 5 / 2 each, up to 3 balls |
| Bump to start · music · flashing LEDs | 7 · 6 · 5 |
| Clear the maze | 5, +3 per item in the vault |
| Style: LQR controller (code shown to the judges) | +5 |
| Style: pick and place a **special object** (announced on race day) and drive it home | +10 |
| Ball drops out of the vault | −5 each |
| Arm hard-coded to ball positions | −4 per ball |
| Robot leaves the track | redo that part of the maze, the clock keeps running |

A full lap is worth 50 points, and 65 with all style points. Ties are broken by the fastest lap.
</details>

The briefing allowed typing each ball's position into the arm by hand. **We found the balls with the gripper camera
instead**, so the arm needed no input other than "start". The cars use LQR, play music and flash LEDs, so every
style point was in reach.

---

## MiniArm: vision-guided pick and place

Code: [`miniarm/app/vault_2d.py`](miniarm/app/vault_2d.py) (race version). Comments are in Chinese; every tuned
number has a note saying where it was measured.

```mermaid
flowchart LR
    S["Scan<br/>3 measured views"] --> L["Locate<br/>ArUco pose + colour"]
    L --> P["Plan<br/>tilt and depth inside servo limits"]
    P --> C["Correct<br/>measured tip error"]
    C --> M["Move<br/>joint-space ramps"]
    M --> V(("vault"))
    L -. "pose off by > 30 mm" .-> X["Stop: arm not where it was told"]
```

1. **Scan.** The arm turns to 3 views chosen from *measured* camera poses: it sags about 8° more than the kinematic
   model, so the views were picked to cover the whole reachable sheet with the real poses. Scanning stops as soon
   as 3 complete balls have been seen. Blobs cut by the image edge get one re-shot from a closer view.
2. **Locate.** Each picture gives its own camera pose: `solvePnP` on the ArUco markers in the picture, with markers
   that disagree with the fit by > 15 px thrown out (one mis-read marker was 207 px off). If this pose differs from the
   joint-chain pose by > 30 mm, the arm has not reached its target, so the program stops instead of grasping blind.
   Ball centres are found by HSV masking and projected onto the plane at stand height. Detections from different views
   within 14 mm of each other are merged.
3. **Plan.** For each ball, the planner searches gripper tilt and grasp depth so that every intermediate step stays
   inside the servo limits with margin. **Far balls** are grasped with the fingertips. For **near balls**, the
   gripper tilts inwards (down to −40°) and the high waypoint moves outwards, which keeps the elbow in range.
4. **Correct.** A short on-site calibration (`calib`) measures how far the fingertip actually lands from the commanded
   point at several radii. The table is interpolated at run time.
5. **Move.** Joint-space velocity ramps with a 90°/s peak (the driver tops out near 95°/s); the gripper opens and closes
   *during* the swing instead of after it. Transfers go up to a safe height, swing, then drop into the vault.

<table>
<tr>
<td width="50%"><img src="media/arm_camera_tyre.jpg" alt="Gripper camera view of the race-day special object, a small yellow tyre, outlined in magenta"></td>
<td><b>The special object.</b> Its shape was kept secret until race day. We only knew it would be the same colour
as the balls, so the program looks for it by colour and area, not by shape. On the day it was a small yellow tyre on a
25 mm post. The arm grasps it just above the post and releases it with the gripper fully open.</td>
</tr>
</table>

**Measured on the real arm**

- Grasps after on-site calibration: **7 / 7**.
- Reachable ball centres: about 95–186 mm from the base, out to ~195 mm with the fingertip grasp.
- Scanning for all 3 balls: **26.7 s → 15.8 s** (fewer, better-chosen views; stop once 3 balls are seen).
- Picking and dropping 3 balls: about **25 s**.

**Things the real arm taught us** (each found in a log or photo, then fixed one at a time)

- The camera pose sags 8° and sits 19 mm lower than the model at the main viewing pose, which cut far balls off the
  image. Viewing poses are now chosen from real marker-derived poses.
- A picture over USB-serial takes 3.5–4.4 s, so the number of views matters more than the speed of motion.
- The arm's wooden base plate has nearly the same HSV as a pale-yellow object; a wide colour range "found" it.

<details>
<summary><b>How to run</b></summary>

Run inside the course's `30529-miniarm` project. That project provides `scaffold/` and `app/markers_2d.py`, which
are course code and not included here.

```
python -m app.vault_2d test                      # offline self-test, no camera or arm needed
python -m app.vault_2d run --rim 55 --special    # race command: scan, pick 3 balls, then the special object
python -m app.click_2d                           # live camera window: click anywhere to move there
```

`app/forward_kinematics.py`, `inverse_kinematics.py`, `jacobian_jog.py` and `camera.py` are our solutions to the
course labs (FK, IK, Jacobian jog, camera), which the race program builds on.
</details>

---

## Cars: two line-followers that must stay together

Hardware: 2 × Pololu 3pi+ 32U4 (5 reflectance sensors, gyro, wheel encoders, bump sensors, buzzer, LEDs).
There are two programs: a **detection version** that reads every corner from the sensors, and a faster
**route-table version** built on top of it.

<p align="center"><img src="media/lap_time_progression.png" width="760" alt="Line chart: car 1 lap time falls from 35.7 s on the survey lap to 20.34 s at time scale 66 percent; dashed reference line at 22.1 s for the detection version"></p>

### 1. Detection version: [`cars/stable/`](cars/stable)

The two cars run mirror images of the same program: car 1 follows the **left** edge of the 7 cm tape, car 2 the
**right** edge. The tape is wider than the sensor row, so following an edge gives a clean measurement.

- **Measurement:** scan the 5 calibrated sensors from the inside out, find the outer end of "our" black run, and
  interpolate the edge position at the 500 crossing.
- **Control:** kinematic unicycle model → lateral-error dynamics → **LQR**, which for this model is exactly a PD law
  (gains from the Riccati equation in closed form, ω_n = 7, ζ = 0.707). A **gyro + edge observer** (bandwidth 15)
  estimates lateral offset and heading. Derivation: [`cars/docs/LQR推导.html`](cars/docs/LQR推导.html).
- **Corners:** a state machine. *Inner corners* (all black) → ramp search outward until the edge is found twice in a row.
  *Outer corners* (tape ends) → a **TURN** state: turn on the spot, ignore readings for the first 45°, hand back to LQR
  as soon as any edge appears after 80°, creep forward 25 mm if nothing is there, and stop at 150°.
- **Frames and lane changes:** the blue boxes and the yellow safehouse frame read like floor, but are always followed
  by a known pattern. Car 2 switches to "red has priority" mode to follow the two red sections into the other lane.
- **Finishing together:** each car counts its corners to know when it is in the final stretch, and a second-half
  speed (BASE2) lines the two cars up in time.
- **Tooling:** an on-car menu stored in EEPROM, a black-box log (press A on the STOP screen to dump the last
  2.4 s over serial, gyro heading included), music and LEDs.

### 2. Route-table version: [`cars/race_hardcode/`](cars/race_hardcode)

Built to go faster. Both cars share one sketch (`#define CAR 1/2`). The route is a table: segment *k* means
"drive straight about L[k] mm, then turn by a given angle", and each corner has a detection type. LQR still holds the
line, and one shared **time table** makes both cars reach their k-th corner at the same moment, so they stay level.

<p align="center"><img src="media/sim_car1_race_speed.png" width="680" alt="Simulated path of car 1 drawn in orange over the track map, following the tape through all corners"></p>

The simulator compiles the **unchanged** Arduino code against mock Pololu headers and drives the cars over a sensor
map made from the track drawing. At race settings it predicted 20.5 s for car 1, and the real car ran 20.34 s.

<details>
<summary><b>Details of the route-table version</b></summary>

- **Survey lap first.** With the time scale off and a low top speed, the car drives the route and prints the measured
  segment lengths, which go back into the table. This replaced the lengths estimated from the track drawing.
- **Corner detection only inside a window** before L[k]:
  - **BLUE**: a light reading between two black ones (the small blue square on the corner), seen twice in a row.
  - **EDGE**: the car rides the turn-side edge, and that side's outer sensor goes white (< 300), then black (≥ 800).
  - **RED** (car 2's lane changes): four red readings in a row. The car turns part of the angle, crosses the diagonal
    until it meets the tape again, then turns the rest.
  - **END**: drive to the wall and stop on the first bump.

  Once a corner is seen, the car drives PRE mm more and turns. If nothing is seen by L[k] plus a margin, it turns
  there anyway and logs a *miss*, so a missed corner costs accuracy, not the run.
- **Heading.** On the straights the gyro holds the heading and LQR keeps the car centred on the tape. Before every turn
  the gyro reference is re-anchored to the average heading measured on the tape (at most ±25°), so gyro drift does not
  build up over the lap.
- **No waiting at corners.** A car that is ahead slows down on the straight so it reaches the corner at
  `next start − 250 ms`, instead of arriving early and stopping. Measured: the longest stop dropped from 0.81 s to 0.04 s.
- **Frames.** Over the start box (first 150 mm) and the yellow safehouse frame (last 230 mm) the car ignores the line and
  drives on the gyro, because the frame colours made the controller think it was off the line.
- **Fitting in 28 KB.** The sketch was at 99 % of flash. Line-sensor calibration was rewritten without `realloc`, and the
  library destructor was removed ([`line_holder.h`](cars/race_hardcode/line_holder.h)), so `malloc`/`free` are no longer
  linked: 28 582 → 27 024 bytes.
- [`plan_times.py`](cars/race_hardcode/plan_times.py) builds the time table from both routes. `TSCL` on the car's menu
  scales the whole table (100 = as planned, 66 = 34 % faster).
- [`sim/`](cars/race_hardcode/sim): sensor noise, motor lag and gyro/encoder scale errors can be injected, and
  `sim_sweep.sh` runs a robustness sweep. The simulator caught several bugs before they reached the car. It also
  showed that a stiffer controller (ω_n 10–13) oscillates once motor lag is added, so ω_n stayed at 7.
- [`实测/`](cars/race_hardcode/实测) holds 46 real black-box logs (survey laps, speed-up steps, two-car runs).
  File names give the setting and the outcome (全过 = full lap OK, 失败 = failed, 丢线 = lost the line).
</details>

### The two versions side by side

| | Detection version | Route-table version |
|---|---|---|
| What it knows about the track | Nothing; every corner comes from the sensors | Measured length, turn angle and detection type of each of its 12 corners |
| Following the tape | LQR on one edge (car 1 left, car 2 right) | LQR on the tape centre; rides the turn-side edge before EDGE/RED corners |
| When to turn | Tape ends → TURN state; all black → search outward | BLUE / EDGE / RED seen inside a window before L[k], otherwise turn at L[k] |
| How far to turn | Turn on the spot until an edge reappears (45° blind, hand back after 80°) | Gyro turn to the table angle; heading re-anchored on every straight |
| Speed and keeping level | Two phase speeds (BASE, BASE2), tuned until both cars' times match; no communication | One shared time table: both cars aim at the same time for every corner |
| Finish | Count corners (car 1: 7th outer corner; car 2: 4 after the second red section), then stop on bump | Last segment: drive to the wall, stop on bump |
| Tuning knobs (on-car menu) | BASE, BASE2, SLOW, CORNER, WN, GAIN, GAP, TARGET, BUMP, FIN | TSCL, VMAX, ACC, VAPP, WIN, TURNW, RIDE, PRE, per-corner TRIM |
| Strength | Needs no map; tolerant of where the car starts | Faster, and the two cars stay level corner by corner |
| Weakness | Top speed held to about 140–150 by false bump triggers | Depends on measured lengths and the gyro; needs a survey lap |
| **Best full lap** | **22.1 s** (car 1, 11-29 lab) | **20.34 s / 20.45 s** (both cars together, TSCL 66) |

<details>
<summary><b>All measured runs</b></summary>

**Detection version** (lab, both cars full course, the two cars' times matched with BASE2):

| Run | Car 1 | Car 2 |
|---|---|---|
| 11-29, first timed run | 14.6 s to the switch point, **22.1 s** full course | 14.7 s / 23.7 s, then BASE2 raised until it matched car 1 |

**Route-table version** (every run below finished the full route; the first two rows are single-car runs, the rest
are both cars running side by side):

| Run | Setting | Car 1 | Car 2 |
|---|---|---|---|
| Survey laps | TSCL off, VMAX 250 | 35.7 s | 39.2 s, 0 misses |
| Time table as planned | TSCL 100 | 31.5 s, 12/12 corners seen | 31.2 s, 12/12, every corner within −110…+70 ms of the table |
| Speed-up 2 | TSCL 94 | ≈ 29.0 s, 0 misses | ≈ 29.0 s |
| Speed-up 3 | TSCL 90 | 27.85 s, 0 misses | 27.85 s, 0 misses; the cars finished **2 ms** apart |
| Speed-up 4 (no waiting at corners) | TSCL 80 | 24.65 s | 24.75 s |
| Speed-up 5 | TSCL 72 | 22.2 s | 22.3 s |
| **Speed-up 7** | **TSCL 66** | **20.34 s** | **20.45 s** |
| Speed-up 8 | TSCL 60 | 18.67 s, 0 misses (table: 18.68 s) | 4 misses, finished but did not stop at the wall |

Going from 35.7 s to 20.3 s took one morning, one menu change per run, with a black-box log read after every run.
</details>

The full engineering log is in [`cars/docs/版本记录.txt`](cars/docs/版本记录.txt) (Chinese), and the design write-up is
in [`cars/docs/方案讲解_2D小车.md`](cars/docs/方案讲解_2D小车.md) (Chinese, with self-test questions at the end).

---

## Repository layout

```
miniarm/app/        arm program (race version) + our lab solutions it depends on
miniarm/out/        on-site tip-error calibration table
cars/stable/        detection-based line followers (car1 / car2)
cars/race_hardcode/ route-table version, time-table planner, simulator, real logs
cars/docs/          design write-up, LQR derivation, version history (Chinese)
vault/              Onshape FeatureScript of our vault
media/              pictures used in this README
```

## How we worked

- **Data before changes, one change at a time.** Every fix above came from a black-box log, a photo or a static
  push test, not a guess. Several guessed fixes in late November made things worse, which is why the rule exists.
- **Simulate what can be simulated:** the arm planner has an offline self-test and a plan-only mode; the cars have
  a simulator that runs the real firmware.
- Developed with Claude Code as a pair-programming assistant. Hardware testing, tuning decisions and the race were ours.
