# UWC-VEX-Override

**Language / 语言:** English | [简体中文](README.zh-CN.md)

VEX V5 Robotics Competition (2026–2027: **Override**) C++ robot code for a 4-motor drivetrain, 2-motor DR4B lift, and pneumatic top claw + flip piston.

---

## Driver Controls (V5 Controller)

| Input | Action | Details |
|---|---|---|
| **Left Stick Up / Down (`Axis3`)** | Drive Forward / Reverse | Arcade drive (voltage control) |
| **Right Stick Left / Right (`Axis1`)** | Turn Left / Right | Arcade drive (`(Axis3 ± Axis1) / 8.3` V) |
| **`L1`** | Raise DR4B Lift | Spins lift motors forward at `60%` |
| **`L2`** | Lower DR4B Lift | Spins lift motors reverse at `50%` |
| *(Release `L1`/`L2`)* | Hold DR4B Lift | Automatically locks lift in `hold` mode |
| **`R1`** | Top Claw Clamp (Close) | Sets `topClawPiston` (Port `A`) to `true` |
| **`R2`** | Top Claw Release (Open) | Sets `topClawPiston` (Port `A`) to `false` |
| **`A`** | Flip Piston Extend | Sets `flipPiston` (Port `B`) to `true` |
| **`B`** | Flip Piston Retract | Sets `flipPiston` (Port `B`) to `false` |

---

## Hardware & Port Configuration

Defined in `include/robotic_config.h` and `src/robotic_config.cpp`:

| Device | Name in Code | Port | Gear / Config | Stopping / Default |
|---|---|---|---|---|
| Front-Left Drive | `leftFront` | `PORT1` | Green (`18:1`), normal | `brake` |
| Back-Left Drive | `leftBack` | `PORT2` | Green (`18:1`), normal | `brake` |
| Front-Right Drive | `rightFront` | `PORT3` | Green (`18:1`), reversed | `brake` |
| Back-Right Drive | `rightBack` | `PORT4` | Green (`18:1`), reversed | `brake` |
| DR4B Left Lift | `dr4bLeft` | `PORT5` | Green (`18:1`), normal | `hold` |
| DR4B Right Lift | `dr4bRight` | `PORT6` | Green (`18:1`), reversed | `hold` |
| Top Claw Solenoid | `topClawPiston` | `ThreeWirePort.A` | `digital_out` | `false` (open) |
| Flip Solenoid | `flipPiston` | `ThreeWirePort.B` | `digital_out` | `false` (retracted) |
| Inertial Sensor *(optional)* | `Inertial` | `PORT10` | Commented out by default | Set `USE_INERTIAL 1` |

---

## How the Code Works

### 1. Project Structure
- **`src/main.cpp`** — Competition entry point (`pre_auton`, `autonomous`, `usercontrol`, and `main`).
- **`include/robotic_config.h` & `src/robotic_config.cpp`** — Hardware port assignments and startup initialization (`vexcodeInit()`).
- **`include/autonomous.h` & `src/autonomous.cpp`** — Movement PD controllers, lift/pneumatic helpers, the 4 Override autonomous routines, and the V5 Brain touchscreen selector.

### 2. Match Lifecycle (`src/main.cpp`)
1. **Startup (`pre_auton`):**
   - Runs `vexcodeInit()` to set drivetrain motors to `brake`, DR4B motors to `hold`, and pneumatics to retracted (`false`).
   - Holds the DR4B lift so it does not sag before the match.
   - Displays the 4-button **Touchscreen Autonomous Selector** on the V5 Brain (`initAutoSelector()`).
2. **Autonomous Period (`autonomous` — 15 seconds):**
   - Runs whichever routine is currently highlighted green on the Brain screen (`runSelectedAuto()`).
   - Stops the drivetrain (`brake`) and locks the lift (`hold`) when finished.
3. **Driver Control (`usercontrol` — 1:45):**
   - Loops every `10 ms`, reading controller sticks and buttons for voltage arcade drive, DR4B lift, top claw, and flip piston.

### 3. Movement & Mechanism Control (`src/autonomous.cpp`)
- **`driveInches(inches, maxSpeed, timeoutMs)`**: Drives straight using motor encoders with a PD loop (`DRIVE_KP`, `DRIVE_KD`) and left/right drift correction (`STRAIGHT_KP`). Stops once within `0.75"` for `150 ms` or when `timeoutMs` expires.
- **`turnByDegrees(deltaDeg, maxSpeed, timeoutMs)`**: Executes a point turn (`+` = clockwise/right, `-` = counter-clockwise/left) using `DRIVE_DEG_PER_90_TURN` and a PD loop (`TURN_KP`, `TURN_KD`).
- **Lift & Pneumatic Helpers**:
  - `liftUp(deg, speed)` / `liftDown(deg, speed)` spin both DR4B motors together (with a 2-second safety timeout) and lock in `hold`.
  - `topClawClamp()` / `topClawRelease()` and `flipExtend()` / `flipRetract()` actuate the solenoids and wait `CLAW_WAIT_MS` (`150 ms`) to settle.

### 4. 15-Second Override Autonomous Routines
**Preload setup:** Load 1 Alliance/Yellow Pin in the top claw with the **Yellow half facing UP** (10 pts when the Quadrant Toggle is set to your Alliance color). Start touching the Field Perimeter in your Quadrant (`SG1`).

Tap one of the 4 buttons on the V5 Brain screen before the match (green = selected):

| Button | Quadrant | What It Does |
|---|---|---|
| **`Left Safe`** *(default)* | Left | Clamps preload → drives off perimeter (`24"`) → raises DR4B (`350°`) → turns `+90°` to Goal → drives in (`12"`) & drops preload → backs off (`-10"`) & lowers lift → turns `-45°` to nearby field Pin → drives (`14"`), clamps it, and backs off (`-6"`) clear of the perimeter (`SC8`). |
| **`Right Safe`** | Right | Exact mirror of `Left Safe` (`-90°` to Goal, `+45°` to field Pin). |
| **`Left + Toggle`** | Left | Scores preload using the same sequence, then turns `-90°` toward the Quadrant wall Toggle, drives in (`16"`) to seat it, waits `200 ms`, and backs off (`-8"`) so the robot is not touching the Toggle (`SC4`) or Field Perimeter (`SC8`). |
| **`Right + Toggle`** | Right | Exact mirror of `Left + Toggle`. |

---

## How to Build, Download, and Run

1. **Open in VS Code:** Open the `UWC-VEX-Override` folder with the **VEX Robotics** extension installed.
2. **Build:** Click **Build** on the VEX bottom toolbar (or `Ctrl+Shift+P` → `VEX: Build`).
3. **Connect & Download:** Power on the V5 Brain, connect via USB (to Brain or paired Controller), verify the green Brain icon, and click **Download** (downloads to **Slot 1**).
4. **Select Routine:** On the V5 Brain, go to **Programs → Competition (Slot 1) → Run**, then tap your desired autonomous routine on the touchscreen.
5. **Run Autonomous:** Because this uses a competition template, trigger the 15-second autonomous using a **VEX Competition Switch** or the V5 Controller (**Programs → Slot 1 → Competition / Timed Run → Autonomous**).

---

## Tuning & Upgrading

### Field Tuning (`src/autonomous.cpp`)
All tunable values are grouped at the top of `src/autonomous.cpp`:
1. **`DRIVE_DEG_PER_90_TURN`** — Tune first on foam tiles so `turnByDegrees(90)` turns an exact 90°.
2. **`LIFT_GOAL_DEG`** — Adjust so the DR4B clears the Quadrant Goal height cleanly.
3. **`DIST_OFF_WALL`, `DIST_TO_GOAL`, `DIST_BACK_FROM_GOAL`, `DIST_TO_SECOND_PIN`, `DIST_TO_TOGGLE`, `DIST_OFF_TOGGLE`** — Fine-tune on the Override field.

### Adding a V5 Inertial Sensor (IMU) Later
1. Plug the IMU into `PORT10` (or your chosen port) and uncomment `Inertial` in `include/robotic_config.h` and `src/robotic_config.cpp`.
2. Change `#define USE_INERTIAL 0` to `#define USE_INERTIAL 1` at the top of `src/autonomous.cpp`.
3. Rebuild and download — `initAutoSelector()` will automatically calibrate the IMU in `pre_auton()`, and `driveInches()` / `turnByDegrees()` will switch to IMU heading-locked PD.
