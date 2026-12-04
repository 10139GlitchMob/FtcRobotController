package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Parker's drive", group = "BIOBUZZ")
@Disabled
public class Drive extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        // STUDENT: Replace only the text inside these quotation marks.
        DcMotor rightMotor = hardwareMap.get(DcMotor.class, "rightDrive");
        DcMotor leftMotor = hardwareMap.get(DcMotor.class, "leftDrive");
        CRServo flyServo = hardwareMap.get(CRServo.class, "servo");
        rightMotor.setPower(0.0);
        leftMotor.setPower(0.0);
        flyServo.setPower(0.0);
        double boost = 1;

        telemetry.addData("Current mode", rightMotor.getMode());
        telemetry.addLine("Ready. Check the supported robot before Start.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // gamepad1 is inherited from the FTC SDK's OpMode class.
            if (gamepad1.left_bumper) {
                boost = 3;
            } else {
                boost = 1;
            }
            leftMotor.setPower(boost * (-gamepad1.left_stick_y + gamepad1.right_stick_x));
            rightMotor.setPower(boost * (gamepad1.left_stick_y + gamepad1.right_stick_x));

            telemetry.addData("X held", gamepad1.x);
            telemetry.update();
        }

        rightMotor.setPower(0.0);
        leftMotor.setPower(0.0);
        flyServo.setPower(0.0);
    }
}
