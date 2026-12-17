package org.firstinspires.ftc.teamcode.biobuzz.robot;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Connects Java names to the robot's motors and servos and applies basic outputs.
 * Each OpMode creates one StarterRobot and calls init() during INIT.
 * This class has no gamepad or autonomous decisions; the OpMode chooses what to do.
 * Hardware setup is adapted from goBILDA's example code (licence notice at the end of this file).
 * This code is for the 2026-2027 goBILDA StarterBot: intake, corner rollers, windmill feeder.
 */
public final class StarterRobot {
    // THE MENTOR'S SETUP SWITCHES. Programs that move the robot by themselves, or feed balls by
    // themselves, check these first. Leave them false until the matching check has been done.
    // Allows automatic driving and turning. Set after the drive-direction check.
    public static final boolean MOTION_ENABLED = true;
    // Allows the camera-aimed programs to run the feeder. Set after shooting has been tested by hand.
    public static final boolean FEED_ENABLED = true;

    // NUMBERS USED BY MORE THAN ONE CLASS. They started as goBILDA's example values.

    // The launcher's normal speed, in encoder ticks per second.
    public static final double LAUNCHER_SPEED = 1250;
    // The wheel counts as "at speed" within this many ticks/second of the requested speed.
    public static final double LAUNCHER_SPEED_TOLERANCE = 50;
    // PIDF = proportional, integral, derivative, and feedforward control.
    // The launcher uses its encoder to hold a requested speed.
    // F supplies an expected output for the requested speed before any correction.
    // P adds correction in proportion to the speed error. We leave I and D at zero.
    // Meeting 13 tunes these. They use different scaling from our drive/aim gains.
    public static final double LAUNCHER_P = 40;
    public static final double LAUNCHER_F = 12.5;

    // Public so reusable subsystems can receive the specific hardware they need.
    // SDK (software development kit) types: DcMotor = direct-current motor;
    // DcMotorEx adds extended controls such as encoder-based velocity requests.
    public DcMotor leftDrive;
    public DcMotor rightDrive;
    public DcMotor intake;
    public DcMotorEx launcher;
    // CRServo = continuous-rotation servo: power controls speed/direction, not an angle.
    public CRServo leftIntakeServo;
    public CRServo rightIntakeServo;
    public CRServo windmillServo;
    private HardwareMap hardware;

    /**
     * Find the robot's motors and servos and set them up. Each program calls this once in INIT.
     * The names in quotes must match the Driver Station robot configuration exactly.
     */
    public void init(HardwareMap hardwareMap) {
        hardware = hardwareMap;
        leftDrive = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive = hardwareMap.get(DcMotor.class, "right_drive");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");
        windmillServo = hardwareMap.get(CRServo.class, "windmill");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        // Positive power on either side rolls toward the intake end of our robot.
        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);
        leftIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // We set drive POWER ourselves; the drive encoders are only read, to measure distance.
        leftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // The launcher uses its encoder to hold the SPEED we ask for.
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        setLauncherGains(LAUNCHER_P, LAUNCHER_F);
        // Start with everything stopped.
        stop();
    }

    // BATTERY. Rules of thumb for the 12 V robot battery, read with the motors stopped.
    static final double BATTERY_FRESH_VOLTS = 13.5;
    static final double BATTERY_SWAP_VOLTS = 12.5;
    static final double BATTERY_CHARGE_VOLTS = 12.0;

    /** Battery voltage right now, as the Hub measures it. It dips while motors are working. */
    public double batteryVolts() {
        if (hardware == null) {
            return Double.NaN;
        }
        for (VoltageSensor sensor : hardware.voltageSensor) {
            double volts = sensor.getVoltage();
            if (volts > 0) {
                return volts;
            }
        }
        return Double.NaN;
    }

    /**
     * The battery line every program shows on the Driver Station during INIT: the voltage
     * and what to do. INIT is the right time to read it because the motors are stopped.
     */
    public String batteryStatus() {
        double volts = batteryVolts();
        if (!Double.isFinite(volts)) {
            return "no reading";
        }
        return String.format("%.1f V: %s", volts, batteryAdvice(volts));
    }

    /** What to do about a battery that reads this many volts with the motors stopped. */
    static String batteryAdvice(double restingVolts) {
        if (restingVolts >= BATTERY_FRESH_VOLTS) {
            return "GOOD, freshly charged";
        } else if (restingVolts >= BATTERY_SWAP_VOLTS) {
            return "GOOD";
        } else if (restingVolts >= BATTERY_CHARGE_VOLTS) {
            return "SWAP before measuring or a match";
        }
        return "CHARGE this battery";
    }

    /** Give the launcher's speed controller new P and F numbers. I and D stay at zero. */
    public void setLauncherGains(double proportionalGain, double feedforwardGain) {
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(proportionalGain, 0, 0, feedforwardGain));
    }

    /** Positive forward drives ahead; positive rotate turns right (clockwise). */
    public void arcadeDrive(double forward, double rotate) {
        // Scale both sides together so neither exceeds the allowed -1 to +1 power.
        double scale = Math.max(1, Math.abs(forward) + Math.abs(rotate));
        double leftPower = (forward + rotate) / scale;
        double rightPower = (forward - rotate) / scale;
        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);
    }

    /** Run the roller and both corner servos together. Negative power reverses them. */
    public void setIntakePower(double power) {
        double limitedPower = Math.max(-1, Math.min(1, power));
        setPower(intake, limitedPower);
        setPower(leftIntakeServo, limitedPower);
        setPower(rightIntakeServo, limitedPower);
    }

    /** True when the wheel's measured speed is close enough to the speed we asked for. */
    public boolean launcherAtSpeed(double wantedTicksPerSecond) {
        double measured = launcher.getVelocity();
        return Double.isFinite(measured)
                && Math.abs(measured - wantedTicksPerSecond) <= LAUNCHER_SPEED_TOLERANCE;
    }

    /** Ask the launcher wheel to hold this speed, in encoder ticks per second. Zero stops it.
     *  Spinning the launcher does not run the feeder. */
    public void setLauncherSpeed(double ticksPerSecond) {
        launcher.setVelocity(ticksPerSecond);
    }

    /** Push balls into the launcher wheel with the windmill. */
    public void setFeederRunning(boolean running) {
        setFeederRunning(running, false);
    }

    /** Reverse the windmill when clearing a jam. Reverse wins over forward feed. */
    public void setFeederRunning(boolean running, boolean reverseWindmill) {
        setPower(windmillServo, reverseWindmill ? -1 : running ? 1 : 0);
    }

    /** Stop every motor and servo. */
    public void stop() {
        setPower(leftDrive, 0);
        setPower(rightDrive, 0);
        setPower(intake, 0);
        setPower(leftIntakeServo, 0);
        setPower(rightIntakeServo, 0);
        if (launcher != null) {
            launcher.setVelocity(0);
        }
        setFeederRunning(false);
    }

    /** Set a motor's or servo's power, skipping parts that were never set up (they are null). */
    private static void setPower(DcMotorSimple device, double power) {
        if (device != null) {
            device.setPower(power);
        }
    }
}

// The hardware setup in this file is adapted from goBILDA's StarterBot example code, which
// carries the licence notice below. The original is kept unchanged under vendor/gobilda/.
/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */
