package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Parker TeleOp", group = "BIOBUZZ")
public class mainTele extends OpMode {

    DcMotor backLeft;
    DcMotor backRight;
    DcMotor intake;
    DcMotor launcher;
    CRServo leftIntake;
    CRServo rightIntake;
    CRServo windmill;


    robotHardware robot = new robotHardware();

    // EXTRA CONTROLS
    extraControlKeys.ControlModes currentMode = extraControlKeys.ControlModes.DRIVING;
    extraControlKeys extraKeys = new extraControlKeys();
    boolean lastChangedMode = true; // prevents rapid cycling


    public void init() {

        robot.init(hardwareMap);

        extraKeys.chosenGamepad = gamepad1;
    }

    @Override
    public void loop() {

        // The rotate was driving and the drive was rotating, so it's now flipped.
        double rotate = gamepad1.left_stick_y;
        double drive = gamepad1.right_stick_x;
        double intakePower = gamepad1.right_trigger;
        boolean leftIntakeRunning;
        boolean rightIntakeRunning;
        boolean windmillRunning;
        double launcherPower = gamepad1.left_trigger;


        double finalRotatePower = Range.clip(rotate * extraKeys.currentMaxDrivingSpeed, -1.0, 1.0);
        double finalDrivePower = Range.clip(drive * extraKeys.currentMaxDrivingSpeed, -1.0, 1.0);
        robot.backLeft.setPower(((2*finalDrivePower) - (finalRotatePower)));
        robot.backRight.setPower(((2*finalDrivePower) + (finalRotatePower)));
        robot.intake.setPower(intakePower);
        double finalLauncherPower = Range.clip(launcherPower * extraKeys.currentMaxLauncherSpeed, -1.0, 1.0);
        robot.launcher.setPower(finalLauncherPower);



        if (gamepad1.left_bumper) {
            leftIntakeRunning = true;
            robot.leftIntake.setPower(-1);
            robot.rightIntake.setPower(1);

        } else {
            leftIntakeRunning = false;
            robot.leftIntake.setPower(0);
            robot.rightIntake.setPower(0);
        }

        if (gamepad1.right_bumper) {
            rightIntakeRunning = true;
            robot.rightIntake.setPower(-1);
            robot.leftIntake.setPower(1);
        } else {
            rightIntakeRunning = false;
            robot.rightIntake.setPower(0);
            robot.leftIntake.setPower(0);
        }

        if (gamepad1.a) {
            windmillRunning = true;
            robot.windmill.setPower(4);
        } else {
            windmillRunning = false;
            robot.windmill.setPower(0);
        }

        if (gamepad1.b) {
            windmillRunning = true;
            robot.windmill.setPower(-2);
        } else {
            windmillRunning = false;
            robot.windmill.setPower(0);
        }



        if (extraKeys.usingExtraControls) {
            extraControls();
        }


        updateTelemetry(rotate, drive, intakePower, leftIntakeRunning, rightIntakeRunning, windmillRunning);




    }

    private void extraControls() {

        modeChanging();
        if (currentMode == extraControlKeys.ControlModes.DRIVING) {
            drivingSpeedChanging();
        } else {
            launcherSpeedChanging();
        }

    }

    private void modeChanging() {

        boolean currentChangeMode = extraKeys.changeMode(); // checks if it's pressed right now

        // CHANGE MODE
        if (currentChangeMode && !lastChangedMode) {
            currentMode = currentMode.nextItem();
        }

        lastChangedMode = currentChangeMode;

    }

    private void drivingSpeedChanging() {

        if (extraKeys.increaseMotorSpeed()) {
            double newSpeed = extraKeys.currentMaxDrivingSpeed + extraKeys.motorSpeedStep;
            if (newSpeed <= extraKeys.maximumMotorSpeed && !extraKeys.changing) {
                extraKeys.changing = true;
                extraKeys.currentMaxDrivingSpeed = newSpeed;
            }

        } else if (extraKeys.decreaseMotorSpeed()) {
            double newSpeed = extraKeys.currentMaxDrivingSpeed - extraKeys.motorSpeedStep;
            if (newSpeed >= extraKeys.minimumMotorSpeed && !extraKeys.changing) {
                extraKeys.changing = true;
                extraKeys.currentMaxDrivingSpeed = newSpeed;
            }
        } else {
            extraKeys.changing = false;
        }

    }

    private void launcherSpeedChanging() {

        if (extraKeys.increaseMotorSpeed()) {
            double newSpeed = extraKeys.currentMaxLauncherSpeed + extraKeys.motorSpeedStep;
            if (newSpeed <= extraKeys.maximumMotorSpeed && !extraKeys.changing) {
                extraKeys.changing = true;
                extraKeys.currentMaxLauncherSpeed = newSpeed;
            }
        } else if (extraKeys.decreaseMotorSpeed()) {
            double newSpeed = extraKeys.currentMaxLauncherSpeed - extraKeys.motorSpeedStep;
            if (newSpeed >= extraKeys.minimumMotorSpeed && !extraKeys.changing) {
                extraKeys.changing = true;
                extraKeys.currentMaxLauncherSpeed = newSpeed;
            }
        } else {
            extraKeys.changing = false;
        }

    }

    private void updateTelemetry(double rotate, double drive, double intakePower, boolean leftIntakeRunning, boolean rightIntakeRunning, boolean windmillRunning) {
        telemetry.addData("rotate: ", rotate);
        telemetry.addData("drive: ", drive);
        telemetry.addData("intake: ", intakePower);
        telemetry.addData("leftIntakeRunning: ", leftIntakeRunning);
        telemetry.addData("leftIntake (power): ", robot.leftIntake.getPower());
        telemetry.addData("rightIntakeRunning: ", rightIntakeRunning);
        telemetry.addData("rightIntake (power): ", robot.rightIntake.getPower());
        telemetry.addData("windmillRunning: ", windmillRunning);
        telemetry.addData("windmill (power): ", robot.windmill.getPower());
        telemetry.addData("chosen gamepad: ", extraKeys.chosenGamepad);
        telemetry.addData("Current Mode: ", currentMode);
        telemetry.addData("Current Drive Motor Speed: ", extraKeys.currentMaxDrivingSpeed);
        telemetry.addData("Current Launcher Motor Speed: ", extraKeys.currentMaxLauncherSpeed);
        telemetry.update();
    }
}
