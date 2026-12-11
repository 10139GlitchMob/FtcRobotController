package org.firstinspires.ftc.teamcode.biobuzz.robot;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Remembers the driver's alliance choice for aiming or autonomous.
 * The OpMode supplies D-pad inputs to update(); targetName() names the alliance, "RED" or "BLUE".
 * The drivers do not pick a cell: TagCamera aims at whichever of the alliance's tag groups faces up.
 * Lock the alliance at Start; if none was chosen yet, the first choice after Start locks it.
 * Autonomous saves its choice at Start and TeleOp restores it, so the drivers pick once per match.
 * No hardware is read or moved here.
 */
public final class TargetSelection {
    /** The INIT help line every program that picks an alliance shows on the Driver Station. */
    public static final String DPAD_HELP = "D-pad LEFT/RIGHT: red/blue";

    // The choice Autonomous made at Start. Static fields last until the robot app restarts.
    private static String savedAlliance;

    private String alliance;
    private boolean locked;
    // Remember last loop so holding a button does not count as repeated presses.
    private boolean wasLeft;
    private boolean wasRight;

    // D-pad left/right: RED/BLUE. Contradictory directions are ignored. Only new presses change it.
    public void update(boolean left, boolean right) {
        if (!locked || alliance == null) {
            if (left && !wasLeft && !right) {
                alliance = "RED";
            }
            if (right && !wasRight && !left) {
                alliance = "BLUE";
            }
        }
        wasLeft = left;
        wasRight = right;
    }

    /** The usual way to call update(): read the D-pad from a gamepad. */
    public void update(Gamepad pad) {
        update(pad.dpad_left, pad.dpad_right);
    }

    public void lockAlliance() {
        locked = true;
    }

    /** Autonomous calls this at Start so TeleOp can carry on with the same choice. */
    public void saveForTeleOp() {
        savedAlliance = alliance;
    }

    /** TeleOp calls this in INIT to start from Autonomous's choice. The D-pad can still change it. */
    public void restoreFromAuto() {
        alliance = savedAlliance;
    }

    public boolean ready() {
        return alliance != null;
    }

    public String allianceLabel() {
        if (alliance == null) {
            return "NOT SELECTED";
        }
        return alliance;
    }

    public String targetName() {
        if (!ready()) {
            return "UNSET";
        }
        return alliance;
    }
}
