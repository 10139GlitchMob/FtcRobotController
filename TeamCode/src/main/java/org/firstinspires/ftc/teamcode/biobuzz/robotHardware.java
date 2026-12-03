package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class robotHardware {

    public DcMotor backLeft;
    public DcMotor backRight;
    public DcMotor intake;
    public DcMotor launcher;
    public CRServo leftIntake;
    public CRServo rightIntake;
    public CRServo windmill;

    public void init(HardwareMap hwMap) {

        backLeft = hwMap.get(DcMotor.class, "left_drive");
        backRight = hwMap.get(DcMotor.class, "right_drive");
        intake = hwMap.get(DcMotor.class, "intake");
        launcher = hwMap.get(DcMotor.class, "launcher");

        leftIntake = hwMap.get(CRServo.class, "left_intake_servo");
        rightIntake = hwMap.get(CRServo.class, "right_intake_servo");
        windmill = hwMap.get(CRServo.class, "windmill");

        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        launcher.setDirection(DcMotorSimple.Direction.REVERSE);

        backLeft.setPower(0.0);
        backRight.setPower(0.0);

    }

}

