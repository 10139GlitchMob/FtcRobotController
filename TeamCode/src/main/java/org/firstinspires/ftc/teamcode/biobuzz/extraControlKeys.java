package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.Gamepad;

public class extraControlKeys {

    public boolean usingExtraControls = true;
    public Gamepad chosenGamepad;
    public boolean functionKey() {
        return chosenGamepad != null && chosenGamepad.y;
    }

    public boolean changeMode() {
        return chosenGamepad != null && chosenGamepad.right_stick_button;
    }

    public boolean dpad_up() {
        return chosenGamepad != null && chosenGamepad.dpad_up;
    }

    public boolean dpad_down() {
        return chosenGamepad != null && chosenGamepad.dpad_down;
    }

    public boolean dpad_left() {
        return chosenGamepad != null && chosenGamepad.dpad_left;
    }

    public boolean dpad_right() {
        return chosenGamepad != null && chosenGamepad.dpad_right;
    }

    // KEYBINDS
    public boolean increaseMotorSpeed() {
        return functionKey() && dpad_up();
    }

    public boolean decreaseMotorSpeed() {
        return functionKey() && dpad_down();
    }

    // MISC VARIABLES
    public double maximumMotorSpeed = 1.0;
    public double minimumMotorSpeed = 0.1;
    public double motorSpeedStep = 0.05;
    public double currentMaxDrivingSpeed = 0.75;
    public double currentMaxLauncherSpeed = 0.55;
    public boolean changing = false;
    public boolean changingLauncher = false;

    // MODES
    public enum ControlModes {
        DRIVING,
        LAUNCHER;

        public ControlModes nextItem() {
            ControlModes[] modes = ControlModes.values();

            // (current index + 1) % total length (for wrap-around)
            int nextIndex = (this.ordinal() + 1) % modes.length;

            return modes[nextIndex];
        }
    }

}
