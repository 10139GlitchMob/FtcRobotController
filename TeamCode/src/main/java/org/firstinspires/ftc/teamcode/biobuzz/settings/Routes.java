package org.firstinspires.ftc.teamcode.biobuzz.settings;

/**
 * The autonomous routes. Each route is one list of steps, read from top to bottom.
 * This file only stores the lists. AutoFollowRoute carries them out one step at a time.
 *
 * The three kinds of step:
 *   drive(inches)   positive drives forward, negative drives backward
 *   turn(degrees)   positive turns right (clockwise), negative turns left
 *   aimAndShoot()   turn to face the alliance's upper tag group, shoot, then turn back to where it was facing
 *
 * A route with no aimAndShoot() line only moves the robot.
 * A drive can travel up to 96 inches. Turns and drives up to 24 inches have four seconds.
 * Longer drives get one extra second per 12 inches beyond 24, up to ten seconds.
 * The defaults use nominal BIOBUZZ field dimensions. Dry-run them on the field before a match.
 */
public final class Routes {
    // Start on red A4 or blue F3, centered across the tile, rear touching the alliance wall.
    // Face straight into the field. A leaves the wall; B also parks on red A5 or blue F2.
    // The field is rotated 180 degrees between alliances, so both turn left toward the zone.
    // Each alliance has its own editable route.
    private static final double LEAVE_INCHES = 18;
    private static final double TILE_INCHES = 24;
    // After moving 18 in off the wall, back up 12 in to leave a nominal 6 in gap.
    // The Loading Zone extends approximately 11 in from the wall.
    private static final double PARK_REVERSE_INCHES = -12;

    // Used when no alliance was picked in INIT, so the robot still earns Leave.
    public static final Step[] LEAVE_ONLY = {
            drive(LEAVE_INCHES),
    };
    public static final Step[] RED_A = {
            drive(LEAVE_INCHES),
    };
    public static final Step[] RED_B = {
            drive(LEAVE_INCHES),
            turn(-90),
            drive(TILE_INCHES),
            turn(90),
            drive(PARK_REVERSE_INCHES),
    };
    public static final Step[] BLUE_A = {
            drive(LEAVE_INCHES),
    };
    public static final Step[] BLUE_B = {
            drive(LEAVE_INCHES),
            turn(-90),
            drive(TILE_INCHES),
            turn(90),
            drive(PARK_REVERSE_INCHES),
    };

    /** The route for the alliance and the A/B choice made in INIT. */
    public static Step[] select(String alliance, boolean routeB) {
        switch (alliance) {
            case "RED":
                return routeB ? RED_B : RED_A;
            case "BLUE":
                return routeB ? BLUE_B : BLUE_A;
            default:
                return null;
        }
    }

    public enum Kind { DRIVE, TURN, AIM_AND_SHOOT }

    /** One line of a route: what to do and, for a drive or turn, how much. */
    public static final class Step {
        public final Kind kind;
        public final double amount;

        private Step(Kind kind, double amount) {
            this.kind = kind;
            this.amount = amount;
        }

        @Override
        public String toString() {
            switch (kind) {
                case DRIVE:
                    return "drive " + amount + " in";
                case TURN:
                    return "turn " + amount + " deg";
                default:
                    return "aim and shoot";
            }
        }
    }

    static Step drive(double inches) {
        return new Step(Kind.DRIVE, inches);
    }

    static Step turn(double degrees) {
        return new Step(Kind.TURN, degrees);
    }

    static Step aimAndShoot() {
        return new Step(Kind.AIM_AND_SHOOT, 0);
    }

    private Routes() {
    }
}
