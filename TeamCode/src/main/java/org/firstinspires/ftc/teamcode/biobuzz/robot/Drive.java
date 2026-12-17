package org.firstinspires.ftc.teamcode.biobuzz.robot;

import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Drives one distance or turns one angle using the drive encoders and a heading sensor.
 * It works out how hard to push and which way to turn, then asks StarterRobot.arcadeDrive()
 * to move the wheels. That is the only place drive motors are powered.
 * An OpMode starts a command once, then calls update() on every loop until DONE or FAULT.
 * No method waits for motion to finish, so the SDK (software development kit) can
 * keep processing Stop and telemetry.
 */
public final class Drive {
    // TICKS PER INCH: how many encoder ticks a drive wheel counts while the robot rolls one inch.
    // Type your measured number in place of the starting number.
    public static final double TICKS_PER_INCH = 45.28;
    //
    // WHERE THE STARTING NUMBER COMES FROM
    // It is this formula, worked out once and rounded to two decimal places:
    //
    //   537.7 / (Math.PI * 96 / 25.4)  = 45.28
    //
    // In words: ticks in one turn of the wheel / inches the robot rolls in one turn of the wheel.
    //
    //   537.7           Ticks in one turn of the wheel. The encoder counts 28 ticks per turn of the
    //                   motor, and the gearbox turns the motor 19.2 times for each turn of the wheel:
    //                   28 x 19.2 is 537.6. goBILDA lists 537.7 because its exact gear ratio is a
    //                   little over 19.2.
    //   96              The wheel's diameter in millimetres.
    //   / 25.4          Turns millimetres into inches (25.4 mm = 1 inch): 96 / 25.4 = 3.780 inches.
    //   Math.PI         Java's name for pi, about 3.1416.
    //   Math.PI * diameter   The distance around the wheel (its circumference), which is how far the
    //                   robot rolls in one turn: 3.1416 x 3.780 = 11.87 inches.
    //
    //   So: 537.7 / 11.87 = 45.28.
    //
    // The formula assumes the wheel never slips and is exactly the size on the box. Meeting 5 checks
    // the number with a tape measure; Meeting 10 works the formula out by hand. If they disagree,
    // trust the tape.

    // Proportional gain (often written Kp): correction power = error * gain.
    // For turns: 10 degrees of error * 0.015 requests 0.15 power, before the power limit.
    public static final double TURN_PROPORTIONAL_GAIN = 0.015;
    // Power per degree of heading error while driving a straight segment.
    public static final double HEADING_HOLD_PROPORTIONAL_GAIN = 0.02;
    public static final double HEADING_TOLERANCE_DEGREES = 2;
    // Power per inch remaining: 2 inches * 0.06 requests 0.12 power.
    public static final double DISTANCE_PROPORTIONAL_GAIN = 0.06;
    public static final double DRIVE_POWER = 0.4;
    private static final double LONG_DRIVE_POWER = 0.8;
    private static final double SHORT_DRIVE_INCHES = 24.0;
    public static final double TURN_POWER = 0.40;
    // Our drivetrain needs more power for a timed, in-place turn.
    static final double AUTOMATIC_TURN_POWER = 0.60;
    // Minimum power that moves our wheels during small in-place turn corrections.
    static final double MINIMUM_PIVOT_POWER = 0.18;
    // Turns and short drives get four seconds. Longer drives get one extra second per 12 inches.
    public static final double COMMAND_TIMEOUT_SECONDS = 4.0;
    private static final double EXTRA_DRIVE_INCHES_PER_SECOND = 12.0;
    // The robot must stay inside its tolerance this long before a command counts as DONE.
    private static final double SETTLE_SECONDS = 0.25;
    private static final double DISTANCE_TOLERANCE_INCHES = 0.5;
    // Minimum power that still moves the robot when a wheel is a little short of, or past, its target.
    // Without it, the last inch or two asks for so little power that the robot sits still until the timeout.
    static final double MINIMUM_DRIVE_POWER = 0.15;
    // A drive also counts as DONE once the robot has stopped this close to its target. Long, fast
    // drives often coast an inch or two past, and chasing that last bit is not worth the time.
    static final double CLOSE_ENOUGH_INCHES = 2.0;
    // "Stopped" means both wheels are moving slower than this, for STOPPED_SECONDS.
    private static final double STOPPED_INCHES_PER_SECOND = 1.0;
    private static final double STOPPED_SECONDS = 0.3;
    private static final double MAXIMUM_HEADING_CORRECTION_POWER = 0.10;

    // An enum gives names to the three possible outcomes of update().
    public enum Result { RUNNING, DONE, FAULT }

    private final StarterRobot robot;
    private final DcMotor leftMotor;
    private final DcMotor rightMotor;
    private final Heading.Source headingSensor;
    // Where each wheel's encoder should read when the current command is finished.
    private int leftTargetTicks;
    private int rightTargetTicks;
    private final Heading.Pose pose = new Heading.Pose();
    private int poseLeftTicks;
    private int poseRightTicks;

    // These fields remember the command between calls to update().
    private boolean turning;
    private double goalHeading;
    private double commandStartedSeconds;
    private double commandTimeoutSeconds;
    private double maximumCommandPower;
    private Result result = Result.DONE;
    private final HeldFor arrived = new HeldFor();
    private final HeldFor stoppedCloseEnough = new HeldFor();
    // Encoder readings and time from the previous update(), to tell whether the wheels are still moving.
    private int lastLeftTicks;
    private int lastRightTicks;
    private double lastUpdateSeconds;
    private String reason = "";

    public Drive(StarterRobot robot, Heading.Source headingSensor) {
        this.robot = robot;
        // The motors are used here only to read their encoders.
        leftMotor = robot.leftDrive;
        rightMotor = robot.rightDrive;
        this.headingSensor = headingSensor;
        resetPoseAtStart();
    }

    /**
     * The checks every program that drives by itself makes at Start. Empty text means it may move.
     * Otherwise the text says why it must stay still.
     */
    public static String whyNotReady(Heading.Hub heading) {
        if (!heading.ready()) {
            return "Not moving: Hub direction is not confirmed in Heading.java, or the IMU gives no heading";
        }
        if (!StarterRobot.MOTION_ENABLED) {
            return "Not moving: MOTION_ENABLED is false in StarterRobot.java";
        }
        return "";
    }

    /** Establish the local position origin after the OpMode resets yaw at Start. */
    public void resetPoseAtStart() {
        poseLeftTicks = leftMotor.getCurrentPosition();
        poseRightTicks = rightMotor.getCurrentPosition();
        pose.reset(headingSensor.degrees());
    }

    /** Estimate X/Y from wheel travel and heading; tire slip can make this inaccurate. */
    public void observePose() {
        double yaw = headingSensor.degrees();
        if (!Double.isFinite(yaw)) {
            return;
        }
        int leftTicks = leftMotor.getCurrentPosition();
        int rightTicks = rightMotor.getCurrentPosition();
        if (!Double.isFinite(pose.heading)) {
            pose.reset(yaw);
        }
        double leftTravelTicks = leftTicks - poseLeftTicks;
        double rightTravelTicks = rightTicks - poseRightTicks;
        double averageTravelTicks = (leftTravelTicks + rightTravelTicks) / 2;
        double averageTravelInches = averageTravelTicks / TICKS_PER_INCH;
        pose.update(averageTravelInches, yaw);
        poseLeftTicks = leftTicks;
        poseRightTicks = rightTicks;
    }

    public double xInches() {
        return pose.x;
    }

    public double yInches() {
        return pose.y;
    }

    public double headingDegrees() {
        return headingSensor.degrees();
    }

    /** Start once. Positive inches go forward; negative inches go backward. */
    public void driveInches(double inches, double now) {
        double power = Math.abs(inches) > SHORT_DRIVE_INCHES ? LONG_DRIVE_POWER : DRIVE_POWER;
        begin(inches, power, now);
    }

    /** Start once. Positive degrees turn right (clockwise); negative degrees turn left. */
    public void turnDegrees(double degrees, double now) {
        begin(0, AUTOMATIC_TURN_POWER, now);
        if (result == Result.FAULT) {
            return;
        }
        if (!Double.isFinite(degrees) || Math.abs(degrees) > 180) {
            fault("Turn must be finite and within +/-180 degrees");
            return;
        }
        goalHeading = Heading.wrap(headingSensor.degrees() + degrees);
        turning = true;
    }

    /** Start once. Turn the shortest way to face this heading (the autonomous uses it to turn back). */
    public void turnToHeading(double heading, double now) {
        begin(0, AUTOMATIC_TURN_POWER, now);
        if (result == Result.FAULT) {
            return;
        }
        if (!Double.isFinite(heading)) {
            fault("Heading to turn to is not a number");
            return;
        }
        goalHeading = Heading.wrap(heading);
        turning = true;
    }

    private void begin(double inches, double requestedPower, double now) {
        stop();
        String problem = null;
        if (!Double.isFinite(inches) || Math.abs(inches) > 96) {
            problem = "Drive distance must be finite and within +/-96 inches";
        } else if (!Double.isFinite(TICKS_PER_INCH) || TICKS_PER_INCH <= 0) {
            problem = "Drive ticks-per-inch calibration must be positive and finite";
        } else if (!Double.isFinite(headingSensor.degrees())) {
            problem = "Heading sensor (IMU) missing/stale at start of step";
        }
        if (problem != null) {
            result = Result.FAULT;
            reason = problem;
            return;
        }
        int travelTicks = (int) Math.round(inches * TICKS_PER_INCH);
        leftTargetTicks = leftMotor.getCurrentPosition() + travelTicks;
        rightTargetTicks = rightMotor.getCurrentPosition() + travelTicks;
        turning = false;
        goalHeading = headingSensor.degrees();
        commandStartedSeconds = now;
        commandTimeoutSeconds = COMMAND_TIMEOUT_SECONDS
                + Math.max(0, Math.abs(inches) - SHORT_DRIVE_INCHES) / EXTRA_DRIVE_INCHES_PER_SECOND;
        maximumCommandPower = requestedPower;
        arrived.reset();
        stoppedCloseEnough.reset();
        lastLeftTicks = leftMotor.getCurrentPosition();
        lastRightTicks = rightMotor.getCurrentPosition();
        lastUpdateSeconds = now;
        reason = "";
        result = Result.RUNNING;
    }

    /** Call each loop using seconds from the same timer used to start the command. */
    public Result update(double now) {
        if (result != Result.RUNNING) {
            return result;
        }
        observePose();
        double yaw = headingSensor.degrees();
        if (!Double.isFinite(yaw)) {
            return fault("Heading sensor (IMU) missing/stale: stop and reinitialize");
        }
        double headingErrorDegrees = Heading.wrap(goalHeading - yaw);
        int leftTicks = leftMotor.getCurrentPosition();
        int rightTicks = rightMotor.getCurrentPosition();
        double leftErrorInches = (leftTargetTicks - leftTicks) / TICKS_PER_INCH;
        double rightErrorInches = (rightTargetTicks - rightTicks) / TICKS_PER_INCH;
        boolean wheelsStopped = wheelsStopped(leftTicks, rightTicks, now);
        if (now - commandStartedSeconds >= commandTimeoutSeconds) {
            return fault(turning
                    ? String.format("Turn timeout: heading %.1f deg, target %.1f deg", yaw, goalHeading)
                    : String.format("Drive timeout: %.1f / %.1f in left to go, heading error %.1f deg",
                            leftErrorInches, rightErrorInches, headingErrorDegrees));
        }
        boolean headingReached = Math.abs(headingErrorDegrees) <= HEADING_TOLERANCE_DEGREES;
        boolean distanceReached = Math.abs(leftErrorInches) <= DISTANCE_TOLERANCE_INCHES
                && Math.abs(rightErrorInches) <= DISTANCE_TOLERANCE_INCHES;
        // A turn finishes on heading. A straight drive finishes on both wheel distances.
        boolean withinTolerance = turning ? headingReached : distanceReached;
        if (arrived.longEnough(now, withinTolerance, SETTLE_SECONDS)) {
            stop();
            return result;
        }
        // A straight drive that has stopped a little short or a little past its target is done too.
        boolean closeEnough = Math.abs(leftErrorInches) <= CLOSE_ENOUGH_INCHES
                && Math.abs(rightErrorInches) <= CLOSE_ENOUGH_INCHES;
        if (!turning && stoppedCloseEnough.longEnough(now, closeEnough && wheelsStopped, STOPPED_SECONDS)) {
            stop();
            return result;
        }

        double turnPower;
        if (turning) {
            turnPower = Heading.correction(goalHeading, yaw, TURN_PROPORTIONAL_GAIN, maximumCommandPower);
            turnPower = Math.copySign(Math.max(Math.abs(turnPower), MINIMUM_PIVOT_POWER), turnPower);
        } else {
            turnPower = Heading.correction(goalHeading, yaw,
                    HEADING_HOLD_PROPORTIONAL_GAIN, MAXIMUM_HEADING_CORRECTION_POWER);
        }
        // Once the wheels reach their distances, keep them still while the drive settles.
        if (headingReached || (!turning && distanceReached)) {
            turnPower = 0;
        }
        if (turning) {
            robot.arcadeDrive(0, turnPower);
        } else {
            // Each wheel wants its own push to finish its own distance. The average of the two
            // is the forward part; half their difference is extra turning. Clockwise heading
            // correction has the same sign during forward and backward travel.
            double leftPush = distancePower(leftErrorInches);
            double rightPush = distancePower(rightErrorInches);
            double forward = (leftPush + rightPush) / 2;
            double rotate = turnPower + (leftPush - rightPush) / 2;
            robot.arcadeDrive(forward, rotate);
        }
        return result;
    }

    private double distancePower(double errorInches) {
        if (Math.abs(errorInches) <= DISTANCE_TOLERANCE_INCHES) {
            return 0;
        }
        double requestedPower = Math.abs(errorInches) * DISTANCE_PROPORTIONAL_GAIN;
        double power = Math.min(maximumCommandPower, Math.max(MINIMUM_DRIVE_POWER, requestedPower));
        return Math.copySign(power, errorInches);
    }

    /** True when both wheels moved slower than STOPPED_INCHES_PER_SECOND since the last update. */
    private boolean wheelsStopped(int leftTicks, int rightTicks, double now) {
        double seconds = now - lastUpdateSeconds;
        double fastestTicks = Math.max(Math.abs(leftTicks - lastLeftTicks), Math.abs(rightTicks - lastRightTicks));
        lastLeftTicks = leftTicks;
        lastRightTicks = rightTicks;
        lastUpdateSeconds = now;
        if (seconds <= 0) {
            return false;
        }
        return fastestTicks / TICKS_PER_INCH / seconds < STOPPED_INCHES_PER_SECOND;
    }

    public void stop() {
        robot.arcadeDrive(0, 0);
        result = Result.DONE;
    }

    private Result fault(String message) {
        stop();
        result = Result.FAULT;
        reason = message;
        return result;
    }

    public String reason() {
        return reason;
    }

    /** Absolute encoder target for the latest command, exposed for tuning telemetry. */
    public int leftTargetTicks() {
        return leftTargetTicks;
    }

    /** Absolute encoder target for the latest command, exposed for tuning telemetry. */
    public int rightTargetTicks() {
        return rightTargetTicks;
    }
}
