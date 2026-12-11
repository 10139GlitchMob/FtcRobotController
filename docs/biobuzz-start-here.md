# BIOBUZZ robot code: start here

For students. This page tells you which program to run, how to run it, and how to read
the Java. The [reference](biobuzz-starterbot.md) lists every setting and the hardware
names for each robot. The step-by-step exercises and worksheets are in the lessons
(Meetings 5 to 13) in the `ftc-2026` repository.

The numbers in the code are starting values. None has been measured on our robots yet.

## Where the code is

Everything is under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/`,
in three folders:

| Folder | What is in it | You open it when |
|---|---|---|
| `programs` | The seven programs you can pick on the Driver Station. | You want to see what a program does. |
| `settings` | `Routes` (the autonomous step lists) and `ShooterCalibration` (the speed table). | You have measured something and need to type it in. |
| `robot` | The parts the programs share: motors, driving, launcher, camera, heading. | You want to know how a part works. |

## The programs

| Driver Station name | File in `programs` | What it does |
|---|---|---|
| TeleOp | `TeleOpBasic.java` | Drive from the gamepad; run the intake and launcher. No camera needed. |
| TeleOp with Aiming | `TeleOpAim.java` | The same, plus hold A to face the chosen tags. |
| Autonomous One Action | `AutoOneAction.java` | The smallest autonomous: one drive, then stop. |
| Autonomous Route | `AutoFollowRoute.java` | Carries out a route: a list of drives, turns and aim-and-shoot steps. |
| Tune Drive | `TuneDrive.java` | One 24-inch drive or one 90-degree turn, so you can measure it. |
| Tune Shooter | `TuneShooter.java` | Change the launcher speed in small steps and see which speed hits from each distance. |
| Tune Launcher PIDF | `TuneLauncherPidf.java` | Change the launcher's P and F and watch how it reaches and holds speed. |

## Run a program

1. Build and install from Android Studio. Saving a file does not update the robot.
2. Pick the program on the Driver Station and press **INIT**. Read the screen. The
   `Battery` line shows the voltage and GOOD, SWAP or CHARGE.
3. Put the robot on its start mark. Clear the area. One person keeps a hand on **STOP**.
4. Press **START**. When the motion ends, write down what the screen says, press
   **STOP**, and only then go to the robot.

Programs that move by themselves stay still until the mentor has set the setup
switches: `MOUNTING_CONFIRMED` in `robot/Heading.java` and `MOTION_ENABLED` in
`robot/StarterRobot.java`. Feeding by itself also needs `FEED_ENABLED`.

## Controls (gamepad 1)

**TeleOp**

| Control | Result |
|---|---|
| Left stick up/down | Drive forward/backward. |
| Right stick left/right | Turn. |
| Right trigger / left trigger | Intake in / out. |
| Hold right bumper | Spin the launcher; it feeds once the wheel is fast enough. |

**Choosing a target (camera programs, during INIT):** D-pad left = RED, right = BLUE.
That is the only choice. Each alliance has two groups of tags on the hive, one on each side; when it
sees both, the camera aims at the group on the robot's side of the hive. Drive to the side
where your alliance's cell is tilted up before you shoot. With only one group in view it aims
at that one, and while A is held it stays on the group it picked. Autonomous Route saves the
choice at START and TeleOp with Aiming starts from it. If TeleOp starts with none, the D-pad still
chooses during the match; the first alliance chosen then stays.

**TeleOp with Aiming:** hold **A** to turn toward the tags for up to three seconds.
With no tag in view, or after three seconds, the right stick turns the robot while A is held.
Hold **A + right bumper** to shoot. The robot feeds once the wheel has stayed at speed
for `TELEOP_SETTLE_SECONDS` (0.2 s) and, with a fresh tag, once it is aligned. The
gamepad buzzes once when the shot is ready, and a PS4 or PS5 gamepad lights up in the
alliance colour. Release **A** to start a new aim attempt. The sticks are gentle near
the middle for fine lining up; a full push is still full power.

The launcher uses the calibrated speed when the camera range is covered by the
table and the normal launcher speed otherwise. After the tag drops out, the robot
estimates the range from how far and which way it has driven, for up to
`RANGE_ESTIMATE_LIMIT_INCHES` (12 in) of driving. Release either button to stop
feeding. Switching between the calibrated and the normal speed starts the settle wait again.

The screen shows the `Target` and a `Shot` line that says what the shooter is doing
or waiting for. The camera and speed table show up only when something is wrong.

Hold **B** to reverse the windmill and clear a jam. Hold the **left trigger** as well
if you also want to reverse the intake. While B is held, the launcher stops and
the shot hold resets.

**Autonomous Route (INIT)** — The top line says `READY: YES` or why not. Choose your
alliance; **A** (the default) is Leave and **B** is Leave + Park. Both
defaults use the same [starting pose for your alliance](biobuzz-starterbot.md#default-autonomous-routes).
With no alliance chosen, the robot still drives Leave. For a route with an
`aimAndShoot()` step, **X** switches dry run on or off. Dry run starts off. When
Autonomous ends, the Driver Station loads TeleOp with Aiming.

**Tune Drive (INIT):** D-pad up/down = 24 inches forward/back, left/right = 90-degree turn.

## Measure things in this order

Change one number at a time, build, and repeat the same test.

| Step | What to do | Where the number is |
|---|---|---|
| 1. Drive direction | Wheels off the floor: stick forward rolls both sides forward. | `robot/StarterRobot.java` |
| 2. Hub direction | The [Hub check](biobuzz-starterbot.md#check-the-hub-direction-before-any-automatic-driving). | `LOGO`, `USB`, `MOUNTING_CONFIRMED` in `robot/Heading.java` |
| 3. Distance and turns | Tune Drive: ask for 24 inches and 90 degrees, measure with a tape. | `TICKS_PER_INCH` in `robot/Drive.java` |
| 4. Shooting | Tune Shooter: find the speed that hits from each range. | The table in `settings/ShooterCalibration.java` |
| 5. Route | Autonomous Route with dry run on (X), until it ends in the right place. | Your list in `settings/Routes.java` |
| 7. Shooting in autonomous | Dry run off, after `FEED_ENABLED` is set. | `FEED_SECONDS` in `robot/ShotTimer.java` |

Start each measuring session on a battery that says GOOD. If it says SWAP, change it and
repeat one measurement you already made to check it still agrees.

## Read the code

Read in this order. Each step adds one idea.

**1. `TeleOpBasic`: inputs to outputs.** Read `loop()`. It runs many times a second.
Each time, it reads the sticks and buttons and tells the robot what to do.
`robot.arcadeDrive(forward, rotate)` is the only way any program moves the wheels.

**2. When your methods run.** The FTC software calls them; you never call them yourself.

| Method | When | What goes in it |
|---|---|---|
| `init()` | Once, at INIT | Find the hardware. |
| `init_loop()` | Repeatedly until START | Menus and things to read before starting. |
| `start()` | Once, at START | Begin the first action. |
| `loop()` | Repeatedly until STOP | Check sensors, decide, set outputs. |
| `stop()` | Once, at STOP | Switch everything off. |

`loop()` must return quickly. It never waits for the robot to arrive somewhere.

**3. `AutoOneAction`: start once, check every loop.** `start()` gives one command:

```java
drive.driveInches(LEAVE_INCHES, timer.seconds());
```

`loop()` asks how it is going and changes the program's **state** when it finishes:

```java
Drive.Result result = drive.update(timer.seconds());
if (result == Drive.Result.DONE) {
    state = State.DONE;
} else if (result == Drive.Result.FAULT) {
    fail(drive.reason());
}
```

The program is always in one state: MOVE, DONE or FAULT. A FAULT means a check failed
and the robot stopped on purpose.

**4. `AutoFollowRoute`: the same thing with a list.** It has the same fields, the same
checks in `start()`, and the same MOVE, DONE and FAULT states. `beginStep()` gives the
command for the next line of the route. An `aimAndShoot()` line adds two states:

```mermaid
flowchart LR
    A[MOVE: a drive or turn] -->|DONE or step fault, next step| A
    A -->|next step is aimAndShoot| B[AIM: turn to face the tags]
    B -->|aimed and allowed| C[SHOOT]
    B -->|not allowed or not lined up| D[MOVE: turn back]
    C --> D
    D -->|DONE or step fault, next step| A
    A -->|no steps left| E[DONE]
```

**5. `TeleOpAim`: the camera.** `TagCamera.update()` reads the tags and `turn()` suggests
turn power. `TeleOpAim` times the driver's feed request and checks the range and launcher speed.
`RangeEstimate` keeps a range for a short drive after the tag drops out.

## What each file in `robot` is for

| File | Job |
|---|---|
| `StarterRobot` | Which robot this is, its hardware names, and the only methods that power a motor or servo. |
| `Drive` | Drives one distance or turns one angle, and says RUNNING, DONE or FAULT. |
| `Heading` | Which way the robot is facing, from the Hub's sensor. The Hub mounting settings are at the top. |
| `Launcher` | Runs one shot: spin up, wait for speed, feed, stop feeding. `startShot` is the only way to start one. |
| `ShotTimer` | Decides which phase of a shot we are in. No hardware. |
| `TagCamera` | The camera: finds the chosen tags, reports range and bearing, decides "aimed". |
| `TargetSelection` | Remembers the alliance chosen on the D-pad, and carries it from Autonomous to TeleOp. |
| `RangeEstimate` | Estimates the range to the tags from the robot's driving after the camera loses them. No hardware. |
| `HeldFor` | Answers "has this been true for long enough?" (arrived, aimed, at speed). |

## If something does not work

| What you see | Check |
|---|---|
| Program missing from the list | The build installed, and you are looking at the right list (TeleOp or Autonomous). |
| Hardware name error at INIT | The Driver Station configuration matches the names for this robot in `StarterRobot`. |
| "Not moving: …" or `READY: NO` | A mentor's setup switch is still off, or the Hub gives no heading. The message names it. |
| Camera `MISSING` | No `Webcam 1` in the Driver Station configuration. The robot drives, but aims and shoots only by hand. |
| Tags not seen | Alliance chosen, sheets for that alliance on the wall, camera tilted up, good light. |
| Drive or turn fault | Autonomous Route tries the next step. Read `Latest step issue` during the run. At the end, `Route issues` lists all recorded issues with their step numbers and reasons. Turns and short drives have four seconds. A 96-inch drive has ten seconds. |
| "Shot skipped: …" | The message says why: dry run, `FEED_ENABLED`, or no speed-table rows around that range. |
| Launcher spins but will not feed in TeleOp with Aiming | Hold A and right bumper together and read the `Shot` line: it says what the shooter is waiting for. With no alliance picked, choose one on the D-pad. Feeding also needs `MOTION_ENABLED` and `FEED_ENABLED`. |

## Words

- **OpMode:** one program you can pick on the Driver Station.
- **Telemetry:** what a program prints on the Driver Station screen.
- **Encoder ticks:** counts from a motor's built-in sensor. We use them for distance and for launcher speed (ticks per second).
- **IMU:** the sensor inside the Control Hub that tells which way the robot faces.
- **Heading:** the direction the robot faces, in degrees. Turning right makes it go up.
- **Range / bearing:** how far away the tags are / how far left or right of the camera's centre.
- **State:** which part of a job a program is doing right now.
- **Enum:** a short list of named choices, such as MOVE, DONE, FAULT.
- **NaN:** "Not a Number". We use it to mean "no reading".
- **Tolerance:** how close counts as close enough.
- **Proportional gain:** correction = error × gain. Ten degrees of error × 0.015 asks for 0.15 power. A separate maximum limits it.
- **PIDF:** the launcher's speed controller. Meeting 13 explains it.
