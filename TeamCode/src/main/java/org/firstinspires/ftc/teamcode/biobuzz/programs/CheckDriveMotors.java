package org.firstinspires.ftc.teamcode.biobuzz.programs;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.biobuzz.robot.StarterRobot;

/** Identify which physical wheel and encoder respond to each configured drive motor. */
@TeleOp(name = "Check Drive Motors", group = "BIOBUZZ Tuning")
@Disabled
public class CheckDriveMotors extends OpMode {
    private static final double TEST_POWER = 0.20;
    private static final double PULSE_SECONDS = 0.35;

    private final StarterRobot robot = new StarterRobot();
    private final ElapsedTime pulseTimer = new ElapsedTime();
    private boolean dpadWasPressed;
    private int pulsingSide;
    private int leftStartTicks;
    private int rightStartTicks;
    private boolean pulseStarted;

    @Override
    public void init() {
        robot.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        showInstructions();
    }

    @Override
    public void start() {
        dpadWasPressed = gamepad1.dpad_left || gamepad1.dpad_right;
    }

    @Override
    public void loop() {
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean dpadPressed = left || right;
        int selectedSide = (right ? 1 : 0) - (left ? 1 : 0);
        if (selectedSide != 0 && !dpadWasPressed) {
            leftStartTicks = robot.leftDrive.getCurrentPosition();
            rightStartTicks = robot.rightDrive.getCurrentPosition();
            pulsingSide = selectedSide;
            pulseTimer.reset();
            pulseStarted = true;
        }
        if (selectedSide != pulsingSide || pulseTimer.seconds() >= PULSE_SECONDS) {
            pulsingSide = 0;
        }
        dpadWasPressed = dpadPressed;

        robot.leftDrive.setPower(pulsingSide < 0 ? TEST_POWER : 0);
        robot.rightDrive.setPower(pulsingSide > 0 ? TEST_POWER : 0);
        showInstructions();
        if (pulseStarted) {
            telemetry.addData("Last pulse raw tick change left / right", "%d / %d",
                    robot.leftDrive.getCurrentPosition() - leftStartTicks,
                    robot.rightDrive.getCurrentPosition() - rightStartTicks);
        }
    }

    @Override
    public void stop() {
        robot.arcadeDrive(0, 0);
    }

    private void showInstructions() {
        telemetry.addData("Robot", StarterRobot.ROBOT);
        telemetry.addData("Configured left motor port", robot.leftDrive.getPortNumber());
        telemetry.addData("Configured right motor port", robot.rightDrive.getPortNumber());
        telemetry.addLine("Lift the drive wheels. After START, hold D-pad LEFT or RIGHT for one pulse.");
        telemetry.addLine("The matching wheel should roll forward and its raw count should increase.");
        telemetry.addLine("Release to test again.");
    }
}
