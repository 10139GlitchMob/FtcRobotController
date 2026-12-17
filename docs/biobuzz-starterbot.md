# BIOBUZZ robot code: reference

For mentors and students who want the whole picture in one place. Students should begin
with [start here](biobuzz-start-here.md). The step-by-step measuring and tuning exercises
are in the lessons (Meetings 5 to 13) in the `ftc-2026` repository.

The code is in three folders under `TeamCode/.../teamcode/biobuzz/`: `programs` (what
appears on the Driver Station), `settings` (`Routes`, `ShooterCalibration`) and `robot`
(everything else named on this page).

Written for FTC SDK 12.0.0. Nothing here has been tuned on our robots yet.

## One job, one place

| Job | The only place it happens |
|---|---|
| Naming the hardware and powering any motor or servo | `StarterRobot` |
| Driving: every program, manual or automatic, ends in `StarterRobot.arcadeDrive(forward, rotate)` | `StarterRobot` |
| Driving a set distance or turning a set angle | `Drive` works out forward and rotate, then calls `arcadeDrive` |
| Turning to face the tags | `TagCamera.turn()` gives the turn power; the program passes it to `arcadeDrive` |
| Spinning the launcher, feeding, running the intake | `StarterRobot.setLauncherSpeed`, `setFeederRunning`, `setIntakePower` |
| One whole shot: spin up, wait for speed, feed, stop feeding | `Launcher.startShot(now, speed, feedSeconds)`, the only way to start one (timing in `ShotTimer`) |
| Reading the camera and deciding "aimed" | `TagCamera` |
| "Has this been true long enough?" (arrived, aimed, at speed) | `HeldFor` |
| Which range needs which launcher speed | The table in `ShooterCalibration` |
| Autonomous routes | The step lists in `Routes` |

## Hardware names

The code is for the 2026-2027 goBILDA StarterBot. Names must match the Driver Station
configuration exactly.

| Part | Name in the configuration |
|---|---|
| Drive motors | `left_drive` (forward), `right_drive` (reverse) |
| Launcher | `launcher` |
| Feeder | `windmill` servo |
| Intake | `intake` motor, `left_intake_servo` (reverse), `right_intake_servo` (forward) |
| Heading sensor | `imu` (the Control Hub's) |
| Camera, for camera programs | `Webcam 1` |

The starting numbers are launcher speed 1250 ticks/s, "at speed" within 50, launcher
P / F 40 / 12.5, and 45.28 ticks per inch. The drive directions reflect the team's wheel
test with the intake end as the front. goBILDA's example code is kept unchanged under
`vendor/gobilda/`.

## Settings and where they live

A value used by one class lives in that class. A value several classes need lives in
`StarterRobot`.

| Setting | File | Set it when |
|---|---|---|
| `MOTION_ENABLED` | `StarterRobot` | The drive-direction check passes. Programs that move by themselves stay still until then. |
| `FEED_ENABLED` | `StarterRobot` | Shooting has been tested by hand. Camera-aimed feeding is off until then. |
| `LAUNCHER_SPEED`, `LAUNCHER_SPEED_TOLERANCE`, `LAUNCHER_P`, `LAUNCHER_F` | `StarterRobot` | Meeting 13, or if the vendor values are clearly wrong. |
| `LOGO`, `USB`, `MOUNTING_CONFIRMED` | `Heading` | The Hub's real mounting has been checked (below). Re-check after moving the Hub. |
| `TICKS_PER_INCH`, drive and turn gains, `DRIVE_POWER`, `AUTOMATIC_TURN_POWER`, `COMMAND_TIMEOUT_SECONDS` | `Drive` | Meetings 5 and 10. |
| Aim gain, maximum turn power, tolerance, `OFFSET_DEGREES` | `TagCamera` | Aiming wobbles, is slow, or shots land to one side. |
| `CAMERA_FACING_DEGREES` | `TagCamera` | The camera is mounted or moved: 0 if it looks out the front (intake end), 180 if out the back. Check: in Tune Shooter with a tag in view, drive forward a little. A shorter range means 0, a longer one 180. A wrong value makes the TeleOp range estimate run the wrong way. |
| `OUR_SIDE_LOOKS_UPRIGHT` | `TagCamera` | Check once on a real hive. In Tune Shooter, stand on one side of the hive with both of your alliance's tag groups in view. `Group seen` should name the cell on your side. If it names the far one, set this to `false`. |
| `RANGE_INCHES`, `SPEED_TICKS_PER_SECOND`, tuner step, cap, tap length, `USE_CAMERA` | `ShooterCalibration` | Meeting 5, and again for each new robot or target. |
| `TELEOP_SETTLE_SECONDS`, `RANGE_ESTIMATE_LIMIT_INCHES` | `ShooterCalibration` | First TeleOp shots fall short (raise the settle time), or shots after driving without the tag miss (change the limit). |
| `FEED_SECONDS` | `ShotTimer` | Meeting 12. |
| The routes | `Routes` | Meetings 5 and 11. |
| `AIM_SECONDS`, `TOTAL_TIMEOUT_SECONDS` | `AutoFollowRoute` | Aiming gives up too soon, or the route needs a different cut-off. |

## Check the Hub direction before any automatic driving

Turns and straight driving use the Hub's heading, so the code has to know how the Hub
is mounted.

1. Label the front of the robot. With power off, see which way the REV logo faces and
   which way the Hub's USB ports point, relative to the robot.
2. Set `LOGO` and `USB` in `Heading.java` to match. The starting guess is logo up,
   USB forward. See [FIRST's mounting diagrams](https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html#physical-hub-mounting).
3. Run **Tune Drive** and press INIT only (the motors stay off). Turn test: twist the
   robot on the floor by hand a quarter turn to the right. The heading on the screen should
   go up by about 90; turning back brings it down.
4. Tilt test: lift the front about 4 inches, then one side. The heading should change by
   only a few degrees each time. A wrong axis can pass the turn test's direction but
   fail this one.
5. If either test fails, fix `LOGO` and `USB` and build again. Do not reverse motors to make up for it.
6. Set `MOUNTING_CONFIRMED = true`. In Meeting 5 students do steps 1 to 5 and the mentor does this one.

## How the autonomous works

A route is one list of steps in `Routes.java`, read from top to bottom:

```java
public static final Step[] RED_A = {
        drive(24),
        aimAndShoot(),
        turn(-90),
        drive(24),
};
```

| Step | What the robot does |
|---|---|
| `drive(inches)` | Drives that far. Negative is backward. |
| `turn(degrees)` | Turns that much. Positive is right (clockwise). |
| `aimAndShoot()` | Turns to face the alliance's higher tag group, looks up the launcher speed for the range the camera reads, shoots for `FEED_SECONDS`, then turns back to the way it was facing. |

There are four editable routes in `settings/Routes.java`, one for each alliance and A/B
route choice. In INIT the D-pad chooses the alliance, and the Driver Station shows the
selected steps. Route A is the default. With no alliance chosen, the robot drives `LEAVE_ONLY`.

### Default autonomous routes

For either route, center the robot across tile **A4 for red** or **F3 for blue**.
Place its rear against the alliance-side perimeter wall and point the front straight
into the field. Confirm the match setup meets G304, including the four POLLEN preloads.

| Button | Route | Steps |
| --- | --- | --- |
| **A** | Leave | Drive forward 18 in and stop. |
| **B** | Leave + Park | Drive forward 18 in, turn left 90°, drive one tile (24 in), turn right 90°, and back up 12 in into red A5 or blue F2. |

The Park route aims to leave the rear of the robot about 6 in from the wall, inside the
Loading Zone's approximately 11 in depth. At the end of AUTO, check that the robot is
clear of the wall for Leave and at least partly inside the Loading Zone for Park.
Walk the path on your field and coordinate the start and parking space with your alliance
partner. Run the route on the robot before relying on the nominal distances in a match.
[FIRST BIOBUZZ Competition Manual, §§9.2–9.4, 10.5.4 and G304](https://ftc-resources.firstinspires.org/ftc/game/cm-html) ·
[FIRST Event Field Setup Guide, §8.3](https://ftc-resources.firstinspires.org/ftc/archive/2027/field/eventfieldguide#page=14)

### Adding a shot to a route

Add an `aimAndShoot()` step once you've verified a shooting position and confirmed the
camera range there is covered by your shot table. X switches dry run on or off in INIT.

**Autonomous Route** is the Meeting 9 one-action program with a list. It
begins a step once, checks on it every loop, and begins the next when it is DONE.

Rules worth knowing:

- **Dry run is off by default,** so a match route shoots. Press X in INIT for dry run:
  the robot aims but does not spin or feed.
- **Shooting needs three things:** dry run off, `FEED_ENABLED = true`, and a speed table
  with rows on both sides of the camera range. If one is missing, the screen says which,
  the shot is skipped, and the route carries on.
- **The robot does not correct its distance.** If the drive before `aimAndShoot()` ends
  outside the table's ranges, change that drive or measure more table rows.
- **If the tags are not lined up within 3 seconds,** the shot is skipped and the route carries on.
- **Turns and drives up to 24 inches have four seconds.** Straight-drive power is
  capped at 40% up to 24 inches and 80% above 24 inches. Turn power is capped at 60%. Longer drives get one
  extra second per 12 inches beyond 24. A 96-inch drive has ten seconds. Longer
  distances need multiple steps.
- **When a drive or turn fails or times out,** Autonomous Route stops that move,
  reports why, and tries the next step from where the robot ended up. Each move
  still needs a usable IMU heading.
- **A straight drive finishes** once both wheel encoders stay within ½ inch of
  their targets for ¼ second, or once the robot has stopped within 2 inches of
  them for 0.3 second (a long drive often coasts a little past). The last few
  inches get at least 15% power so a small correction still moves the robot.
  Heading correction runs during travel. Turns finish
  when the heading stays within 2° of its target for ¼ second.
- **The program stops itself at 28 seconds.** Budget for each step's timeout and
  about 12 seconds for an `aimAndShoot()`.
- Hive tags move when the hive tips, so the code uses them only to aim, never to work
  out where the robot is on the field.
- Camera range is measured in the camera's own frame. It is not the same as a tape
  measure on the floor, so always use the number on the screen.

## The order to measure things

| What | Program | Lesson |
|---|---|---|
| Hub direction and drive direction | Tune Drive, Tune Shooter | Meeting 5 setup guide |
| Launcher speed for each range | Tune Shooter | Meetings 5 and 12 |
| Ticks per inch and turns | Tune Drive | Meetings 5 and 10 |
| One-action autonomous | Autonomous One Action | Meeting 9 |
| A route | Autonomous Route, dry run on (X) | Meetings 5 and 11 |
| Shooting in autonomous, feed time | Autonomous Route, dry run off | Meeting 12 |
| Launcher P and F | Tune Launcher PIDF | Meeting 13 |

Change one number at a time, and measure again after any change to the robot.

## Checking the code without a robot

The tests in `TeamCode/src/test/java` use fake motors. Run them with
`./gradlew :TeamCode:testDebugUnitTest`. They do not depend on the numbers students tune.
