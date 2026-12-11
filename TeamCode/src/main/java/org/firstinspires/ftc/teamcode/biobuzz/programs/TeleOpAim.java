package org.firstinspires.ftc.teamcode.biobuzz.programs;

import org.firstinspires.ftc.teamcode.biobuzz.settings.*;
import org.firstinspires.ftc.teamcode.biobuzz.robot.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * Adds held camera aiming to manual driving. Read the baseline TeleOp first.
 * Each loop reads the selected target, chooses drive outputs, then chooses feed outputs.
 * TagCamera supplies measurements; this OpMode times feeding and commands StarterRobot.
 * The screen stays short for the drivers. TuneShooter and TuneDrive show the detailed numbers.
 */
@TeleOp(name = "TeleOp with Aiming", group = "BIOBUZZ")
public class TeleOpAim extends OpMode {
    private static final double AIM_TIMEOUT_SECONDS = 3.0;

    private final StarterRobot robot = new StarterRobot();
    private TagCamera aim;
    private final TargetSelection selection = new TargetSelection();
    private final ElapsedTime clock = new ElapsedTime();
    private final HeldFor aimHold = new HeldFor();
    // Feeding waits until the wheel has held its speed for a moment after A + RB are pressed.
    private final HeldFor settleHold = new HeldFor();
    private boolean wheelSettled;
    private boolean settledOnCameraSpeed;
    // Heading is used only to estimate the range after the camera loses the tag.
    private Heading.Hub heading;
    private final RangeEstimate rangeEstimate = new RangeEstimate(TagCamera.CAMERA_FACING_DEGREES,
            Drive.TICKS_PER_INCH, ShooterCalibration.RANGE_ESTIMATE_LIMIT_INCHES);
    private String estimateTarget = "";
    // Gamepad feedback: one short buzz when a held shot is ready to feed, and the light bar in the
    // alliance colour. It buzzes once per shot, not for every ball.
    private boolean wasReadyToFeed;
    private String lightBarAlliance = "";

    @Override
    public void init() {
        robot.init(hardwareMap);
        aim = new TagCamera(hardwareMap);
        heading = new Heading.Hub(hardwareMap);
        selection.restoreFromAuto();
    }

    @Override
    public void init_loop() {
        telemetry.addData("Battery", robot.batteryStatus());
        selection.update(gamepad1);
        aim.update(selection, false);
        showAllianceOnGamepad();
        showTarget();
        showCamera();
        if (!selection.ready()) {
            telemetry.addLine(TargetSelection.DPAD_HELP);
        }
    }

    @Override
    public void start() {
        aimHold.reset();
        settleHold.reset();
        wheelSettled = false;
        selection.lockAlliance();
        aim.setTarget(selection.targetName());
    }

    /** One line: the alliance the robot aims for. The camera picks that alliance's upper tag group. */
    private void showTarget() {
        telemetry.addData("Target", selection.allianceLabel());
    }

    /** One line about the camera, shown in INIT, and in a match only when something is wrong. */
    private void showCamera() {
        telemetry.addData("Camera", "%s, %s", aim.cameraStatus(),
                aim.fresh ? "tag in view" : "no tag in view");
    }

    @Override
    public void loop() {
        boolean aimHeld = gamepad1.a;
        boolean spinHeld = gamepad1.right_bumper;
        boolean reverseWindmill = gamepad1.b;
        boolean spinRequested = spinHeld && !reverseWindmill;
        // Only matters when no alliance was picked before Start; after that the alliance is locked.
        selection.update(gamepad1);
        // Holding A locks the tag group the camera picked until A is let go.
        aim.update(selection, aimHeld);
        // The camera's range, or after the tag drops out, an estimate from how far the robot drove.
        if (!selection.targetName().equals(estimateTarget)) {
            estimateTarget = selection.targetName();
            rangeEstimate.forget();
        }
        double forwardTicks = (robot.leftDrive.getCurrentPosition() + robot.rightDrive.getCurrentPosition()) / 2.0;
        double range = rangeEstimate.update(aim.fresh ? aim.range : Double.NaN,
                aim.fresh ? aim.bearing : Double.NaN, heading.degrees(), forwardTicks);
        double tableSpeed = ShooterCalibration.speedFor(range);
        boolean useCameraSpeed = aimHeld && Double.isFinite(tableSpeed);
        double wantedSpeed = useCameraSpeed ? tableSpeed : StarterRobot.LAUNCHER_SPEED;
        boolean feedRequested = aimHeld && spinRequested && selection.ready()
                && StarterRobot.MOTION_ENABLED && StarterRobot.FEED_ENABLED;
        double now = clock.seconds();
        boolean aimTimedOut = aimHold.longEnough(now, aimHeld, AIM_TIMEOUT_SECONDS);
        boolean speedReady = robot.launcherAtSpeed(wantedSpeed);
        // A new press, or a change in speed source (camera or estimate starts or runs out), settles again.
        if (!feedRequested || useCameraSpeed != settledOnCameraSpeed) {
            wheelSettled = false;
            settleHold.reset();
        }
        settledOnCameraSpeed = useCameraSpeed;
        if (settleHold.longEnough(now, feedRequested && speedReady, ShooterCalibration.TELEOP_SETTLE_SECONDS)) {
            wheelSettled = true;
        }
        // With a usable tag, wait for alignment or let the driver's held shot proceed at the limit.
        boolean readyToFeed = wheelSettled && (!aim.fresh || aim.aligned || aimTimedOut);
        boolean feed = readyToFeed && speedReady;
        updateDriving(aimHeld, aimTimedOut);
        updateLauncherAndIntake(aimHeld, spinRequested, wantedSpeed, feed, reverseWindmill);
        if (readyToFeed && !wasReadyToFeed) {
            gamepad1.rumble(200);
        }
        wasReadyToFeed = readyToFeed;
        showAllianceOnGamepad();

        // The driver's screen: what we aim at, what the shooter is doing, and only real problems.
        showTarget();
        if (!selection.ready()) {
            telemetry.addLine(TargetSelection.DPAD_HELP);
        }
        telemetry.addData("Shot", shotStatus(aimHeld, spinRequested, speedReady, feed, useCameraSpeed, aimTimedOut));
        if (aim.cameraState() != VisionPortal.CameraState.STREAMING) {
            showCamera();
        }
        String tableProblem = ShooterCalibration.tableProblem();
        if (!tableProblem.isEmpty()) {
            telemetry.addData("Speed table problem", tableProblem);
        }
    }

    /** Light the gamepad in the alliance colour. Only gamepads with a light bar (PS4, PS5) show it. */
    private void showAllianceOnGamepad() {
        String alliance = selection.allianceLabel();
        if (alliance.equals(lightBarAlliance)) {
            return;
        }
        lightBarAlliance = alliance;
        if (alliance.equals("RED")) {
            gamepad1.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else if (alliance.equals("BLUE")) {
            gamepad1.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
        }
    }

    /** A few words on what the shooter is doing, for a glance at the Driver Station. */
    private String shotStatus(boolean aimHeld, boolean spinRequested, boolean speedReady, boolean feed,
                              boolean useCameraSpeed, boolean aimTimedOut) {
        if (feed) {
            return "SHOOTING";
        }
        if (!spinRequested) {
            return "off";
        }
        if (aimHeld && !selection.ready()) {
            return "no alliance picked: no auto shots";
        }
        if (!speedReady) {
            return "spinning up";
        }
        if (!aimHeld) {
            return "at speed: hold A to shoot";
        }
        if (!useCameraSpeed) {
            return "no tag: shooting at preset speed";
        }
        if (!aim.fresh) {
            return "no tag: speed for estimated range";
        }
        return aim.aligned || aimTimedOut ? "about to shoot" : "lining up";
    }

    private void updateDriving(boolean aimHeld, boolean aimTimedOut) {
        if (aimHeld && aim.fresh && !aimTimedOut) {
            robot.arcadeDrive(0, aim.turn());
        } else if (aimHeld) {
            // No tag in view, or the aim time is up: the driver turns by hand while A stays held.
            robot.arcadeDrive(0, gamepad1.right_stick_x);
        } else {
            robot.arcadeDrive(-gamepad1.left_stick_y, gamepad1.right_stick_x);
        }
    }

    private void updateLauncherAndIntake(boolean aimHeld, boolean spinRequested, double wantedSpeed,
                                         boolean feed, boolean reverseWindmill) {
        if (spinRequested) {
            robot.setLauncherSpeed(wantedSpeed);
        } else {
            robot.setLauncherSpeed(0);
        }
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
