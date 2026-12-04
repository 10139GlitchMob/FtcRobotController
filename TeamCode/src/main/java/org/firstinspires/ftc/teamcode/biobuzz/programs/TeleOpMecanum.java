package org.firstinspires.ftc.teamcode.biobuzz.programs;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.biobuzz.robot.Heading;
import org.firstinspires.ftc.teamcode.biobuzz.robot.HeldFor;

/**
 * Drive-only TeleOp for a custom four-motor mecanum drivetrain, with heading hold.
 * Configure four motors named front_left_drive, front_right_drive,
 * back_left_drive and back_right_drive, as viewed from behind the robot,
 * and the Hub's IMU named imu. Select Core Hex as the motor type for this robot.
 * With the robot viewed from above, the wheel rollers should form an X.
 *
 * Gamepad 1: left stick drives forward/backward and strafes; right stick X turns.
 * Directions are relative to the robot's front. Once the turn stick is released and
 * the robot has stopped coasting, the IMU holds that heading while driving, strafing
 * or standing still. Hold the left bumper for slow mode.
 */
@TeleOp(name = "TeleOp Mecanum", group = "BIOBUZZ")
@Disabled
public class TeleOpMecanum extends OpMode {
    private static final double DRIVE_POWER = 1.0;
    private static final double SLOW_DRIVE_POWER = 0.35;
    private static final double TURN_DEADBAND = 0.05;

    // This robot's Control Hub: REV logo faces up and USB ports face the rear.
    // Heading.LOGO and Heading.USB describe the starter robots, not this one.
    private static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_FACING =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection USB_FACING =
            RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;

    // Front left, front right, back left, back right.
    private final DcMotor[] wheels = new DcMotor[4];
    private Heading.Hub imu;
    private final HeadingHold headingHold = new HeadingHold();

    @Override
    public void init() {
        // These directions assume the left and right motors are mounted as mirror images.
        // With the wheels raised, check that pushing forward rolls every wheel forward.
        wheels[0] = initMotor("front_left_drive", DcMotor.Direction.REVERSE);
        wheels[1] = initMotor("front_right_drive", DcMotor.Direction.FORWARD);
        wheels[2] = initMotor("back_left_drive", DcMotor.Direction.REVERSE);
        wheels[3] = initMotor("back_right_drive", DcMotor.Direction.FORWARD);
        imu = new Heading.Hub(hardwareMap, LOGO_FACING, USB_FACING);

        telemetry.addLine("Left stick: drive/strafe. Right stick: turn. Left bumper: slow.");
        telemetry.addLine("Release the turn stick to hold the current heading.");
    }

    @Override
    public void init_loop() {
        double heading = imu.degrees();
        telemetry.addData("Hub logo / USB", "%s / %s", LOGO_FACING, USB_FACING);
        telemetry.addData("Heading, clockwise degrees", "%.1f", heading);
        telemetry.addData("Heading hold", Double.isFinite(heading)
                ? "Ready at START" : "IMU unavailable: manual driving only");
        telemetry.addLine("Turn by hand: clockwise heading should increase.");
    }

    private DcMotor initMotor(String name, DcMotor.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setPower(0);
        motor.setDirection(direction);
        // Power control works with or without encoder cables connected.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    @Override
    public void loop() {
        // Slow mode scales the driver's inputs only, so heading hold keeps its full strength.
        // Stick Y is negative when pushed forward. Positive strafe/turn means right (clockwise).
        double speed = gamepad1.left_bumper ? SLOW_DRIVE_POWER : DRIVE_POWER;
        double forward = -gamepad1.left_stick_y * speed;
        double strafe = gamepad1.left_stick_x * speed;
        boolean turning = Math.abs(gamepad1.right_stick_x) > TURN_DEADBAND;
        double heading = imu.degrees();
        double hold = headingHold.update(getRuntime(), heading, turning);
        double rotate = turning ? gamepad1.right_stick_x * speed : hold;

        double[] powers = {
                forward + strafe + rotate,
                forward - strafe - rotate,
                forward - strafe + rotate,
                forward + strafe - rotate,
        };
        // Divide all four by the same number to keep their proportions within -1 to +1.
        double maximum = 1.0;
        for (double power : powers) {
            maximum = Math.max(maximum, Math.abs(power));
        }
        for (int i = 0; i < wheels.length; i++) {
            powers[i] /= maximum;
            wheels[i].setPower(powers[i]);
        }

        telemetry.addData("Mode", gamepad1.left_bumper ? "Slow" : "Normal");
        telemetry.addData("Heading hold", !Double.isFinite(heading) ? "IMU unavailable: manual driving only"
                : turning ? "Manual turn"
                : Double.isNaN(headingHold.targetDegrees) ? "Settling" : "Holding");
        telemetry.addData("Heading / target, clockwise degrees", "%.1f / %.1f",
                heading, headingHold.targetDegrees);
        telemetry.addData("Forward / strafe / turn", "%.2f / %.2f / %.2f", forward, strafe, rotate);
        telemetry.addData("Wheels FL / FR / BL / BR", "%.2f / %.2f / %.2f / %.2f",
                powers[0], powers[1], powers[2], powers[3]);
    }

    @Override
    public void stop() {
        // Also handles Stop after an incomplete hardware initialization.
        for (DcMotor motor : wheels) {
            if (motor != null) {
                motor.setPower(0);
            }
        }
    }

    /** Heading-hold decisions without hardware, so they can be unit tested. */
    static final class HeadingHold {
        // Starting values to tune on the robot. A 5-degree error requests 0.10 turn power.
        // If it oscillates, reduce KP. If correction is weak, increase it gradually.
        static final double KP = 0.02;
        static final double MAX_CORRECTION = 0.20;
        static final double TOLERANCE_DEGREES = 1.0;
        // After the turn stick is released, wait this long for the robot to stop coasting
        // before capturing the heading, so it isn't pulled back to where the stick let go.
        static final double SETTLE_SECONDS = 0.2;

        private final HeldFor settled = new HeldFor();
        // NaN means there is no target: turning, settling, or the IMU is unavailable.
        double targetDegrees = Double.NaN;

        /** Clockwise-positive turn power that holds the heading; 0 while turning or settling. */
        double update(double now, double headingDegrees, boolean turning) {
            boolean canHold = !turning && Double.isFinite(headingDegrees);
            if (!settled.longEnough(now, canHold, SETTLE_SECONDS)) {
                // Forgetting the target means IMU recovery can never turn toward a stale goal.
                targetDegrees = Double.NaN;
                return 0;
            }
            if (Double.isNaN(targetDegrees)) {
                targetDegrees = headingDegrees;
            }
            if (Math.abs(Heading.wrap(targetDegrees - headingDegrees)) <= TOLERANCE_DEGREES) {
                return 0;
            }
            return Heading.correction(targetDegrees, headingDegrees, KP, MAX_CORRECTION);
        }
    }
}
