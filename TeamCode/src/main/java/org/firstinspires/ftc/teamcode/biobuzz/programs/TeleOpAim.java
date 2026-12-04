package org.firstinspires.ftc.teamcode.biobuzz.programs;

import org.firstinspires.ftc.teamcode.biobuzz.settings.*;
import org.firstinspires.ftc.teamcode.biobuzz.robot.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Adds held camera aiming to manual driving. Read the baseline TeleOp first.
 * Each loop reads the selected target, chooses drive outputs, then chooses feed outputs.
 * TagCamera supplies measurements; this OpMode times feeding and commands StarterRobot.
 */
@TeleOp(name = "TeleOp with Aiming", group = "BIOBUZZ")
public class TeleOpAim extends OpMode {
    private static final double AIM_TIMEOUT_SECONDS = 3.0;

    private final StarterRobot robot = new StarterRobot();
    private TagCamera aim;
    private final TargetSelection selection = new TargetSelection();
    private final ElapsedTime clock = new ElapsedTime();
    private final HeldFor aimHold = new HeldFor();
    private final HeldFor cameraFeedHold = new HeldFor();
    private final HeldFor presetFeedHold = new HeldFor();

    @Override
    public void init() {
        robot.init(hardwareMap);
        aim = new TagCamera(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addData("Battery", robot.batteryStatus());
        selection.update(gamepad1, true);
        aim.setTarget(selection.targetName());
        aim.update(false);
        showSelection();
        telemetry.addLine("D-pad LEFT: red | RIGHT: blue | UP: SCORING (far side) | DOWN: AUDIENCE");
        telemetry.addLine(selection.ready() ? "Selection ready. Confirm the cell is upward-facing."
                : "Select BOTH alliance and cell before Start. No assisted motion without selection.");
    }

    @Override
    public void start() {
        aimHold.reset();
        cameraFeedHold.reset();
        presetFeedHold.reset();
        selection.lockAlliance();
        aim.setTarget(selection.targetName());
    }

    private void showSelection() {
        telemetry.addData("Alliance", selection.allianceLabel());
        telemetry.addData("Cell", selection.cellLabel());
        telemetry.addData("Target", selection.targetName());
        telemetry.addData("Camera / FPS", "%s / %.1f", aim.cameraState(), aim.framesPerSecond());
        telemetry.addData("Selected tag visible / fresh", "%s / %s", aim.target != null, aim.fresh);
    }

    @Override
    public void loop() {
        boolean aimHeld = gamepad1.a;
        boolean spinHeld = gamepad1.right_bumper;
        boolean reverseWindmill = gamepad1.b && robot.windmillServo != null;
        boolean spinRequested = spinHeld && !reverseWindmill;
        // Change cells only with aim and launch released. A blocked press must be released/repressed.
        selection.update(gamepad1, !aimHeld && !spinHeld);
        aim.setTarget(selection.targetName());
        aim.update(aimHeld);
        double tableSpeed = ShooterCalibration.speedFor(aim.range);
        boolean rangeCovered = Double.isFinite(tableSpeed);
        boolean useCameraSpeed = aimHeld && aim.fresh && rangeCovered;
        double wantedSpeed = useCameraSpeed ? tableSpeed : StarterRobot.LAUNCHER_SPEED;
        boolean feedRequested = aimHeld && spinRequested && selection.ready()
                && StarterRobot.MOTION_ENABLED && StarterRobot.FEED_ENABLED;
        double now = clock.seconds();
        boolean aimTimedOut = aimHold.longEnough(now, aimHeld, AIM_TIMEOUT_SECONDS);
        // A change in speed source starts a fresh hold, including when the camera loses the tag.
        boolean cameraDelayDone = cameraFeedHold.longEnough(now, feedRequested && useCameraSpeed,
                ShooterCalibration.TELEOP_FEED_DELAY_SECONDS);
        boolean presetDelayDone = presetFeedHold.longEnough(now, feedRequested && !useCameraSpeed,
                ShooterCalibration.TELEOP_FEED_DELAY_SECONDS);
        boolean feedDelayDone = cameraDelayDone || presetDelayDone;
        // With a usable tag, wait for alignment or let the driver's held shot proceed at the limit.
        boolean readyToFeed = feedDelayDone && (!aim.fresh || aim.aligned || aimTimedOut);
        updateDriving(aimHeld, aimTimedOut);
        updateLauncherAndIntake(aimHeld, spinRequested, wantedSpeed, readyToFeed, reverseWindmill);
        showSelection();
        telemetry.addLine("Alliance locked. Release A/right bumper, then D-pad UP/DOWN to choose next cell.");
        if (!selection.ready()) {
            telemetry.addLine("No target selected: Stop and INIT to select alliance/cell.");
        }
        telemetry.addData("Aligned / range covered by speed table", "%s / %s", aim.aligned, rangeCovered);
        telemetry.addData("Launcher speed source", useCameraSpeed ? "Camera range" : "Default preset");
        telemetry.addData("Aim held / bearing error degrees", "%s / %.2f",
                aimHeld, aim.bearing - TagCamera.OFFSET_DEGREES);
        telemetry.addData("Aim time limit reached", aimTimedOut);
        telemetry.addData("Feed delay elapsed", feedDelayDone);
        String tableProblem = ShooterCalibration.tableProblem();
        if (!tableProblem.isEmpty()) {
            telemetry.addData("Speed table problem", tableProblem);
        }
        telemetry.addData("Bearing degrees / camera XY range inches", "%.1f / %.1f", aim.bearing, aim.range);
        telemetry.addData("Frame age seconds", aim.ageSeconds);
        telemetry.addData("Motion / feed enabled", "%s / %s", StarterRobot.MOTION_ENABLED, StarterRobot.FEED_ENABLED);
        telemetry.addData("Controls", "A aims, RB spins, hold A + RB for %.1f s to feed",
                ShooterCalibration.TELEOP_FEED_DELAY_SECONDS);
        telemetry.addData("Hold B to reverse windmill", reverseWindmill ? "Reversing" : "Released");
    }

    private void updateDriving(boolean aimHeld, boolean aimTimedOut) {
        if (aimHeld) {
            robot.arcadeDrive(0, aimTimedOut ? 0 : aim.turn());
        } else {
            robot.arcadeDrive(-gamepad1.left_stick_y, gamepad1.right_stick_x);
        }
        telemetry.addData("Motors", "left (%.2f), right (%.2f)",
                robot.leftDrive.getPower(), robot.rightDrive.getPower());
    }

    private void updateLauncherAndIntake(boolean aimHeld, boolean spinRequested, double wantedSpeed,
                                         boolean readyToFeed, boolean reverseWindmill) {
        if (spinRequested) {
            robot.setLauncherSpeed(wantedSpeed);
        } else {
            robot.setLauncherSpeed(0);
        }
        double speed = robot.launcher.getVelocity();
        boolean speedReady = robot.launcherAtSpeed(wantedSpeed);
        boolean feed = readyToFeed && speedReady;
        robot.setFeederRunning(feed, reverseWindmill);
        double intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        if (aimHeld && !reverseWindmill) {
            // During aiming, the intake helps only when feeding is permitted.
            intakePower = 0;
            if (feed) {
                intakePower = 0.5;
            }
        }
        robot.setIntakePower(intakePower);
        telemetry.addData("Feeding", feed);
        telemetry.addData("Launcher at speed", speedReady);
        telemetry.addData("Launcher ticks/second wanted / measured", "%.0f / %.0f", wantedSpeed, speed);
    }

    @Override
    public void stop() {
        try {
            robot.stop();
        } finally {
            if (aim != null) {
                aim.close();
            }
        }
    }
}
