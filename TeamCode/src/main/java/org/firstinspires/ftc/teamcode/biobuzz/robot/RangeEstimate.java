package org.firstinspires.ftc.teamcode.biobuzz.robot;

/**
 * Estimates the range to the tags after the camera loses them, from how the robot has moved since.
 *
 * When the camera sees the tags, we remember WHERE the tags are compared with the robot: the range,
 * and the direction (the robot's heading + which way the camera points - the camera's bearing).
 * After that, Heading.Pose adds up the robot's movement from the drive encoders and the heading.
 * The new range is the straight-line distance from the robot's new position to the tags.
 *
 * This is the law of cosines done with X and Y:
 *   driving straight at the tags 10 in from 60 in leaves 50 in;
 *   driving 10 in at 60 degrees to the tags gives sqrt(60^2 + 10^2 - 2 x 60 x 10 x cos 60) = 55.7 in;
 *   turning in place changes nothing, because the robot has not moved.
 * It treats the camera as if it sits at the robot's turning centre, so a turn in place does not
 * change the estimate even though the real camera swings a little.
 * Wheel slip makes the estimate drift, so it is only trusted for a short drive (limitInches).
 * No hardware is read here; the OpMode passes in the numbers.
 */
public final class RangeEstimate {
    private final double cameraFacingDegrees;
    private final double ticksPerInch;
    private final double limitInches;
    // Where the tags are, in inches, from where the robot was when the camera last saw them.
    // X is the robot's forward at heading 0, Y is to its right. NaN means nothing to estimate from.
    private double tagX = Double.NaN;
    private double tagY = Double.NaN;
    private final Heading.Pose robot = new Heading.Pose();
    private double lastTicks;
    private double inchesDriven;

    /**
     *   cameraFacingDegrees  which way the camera points, clockwise from the robot's front (0 or 180)
     *   ticksPerInch         drive encoder ticks per inch of travel
     *   limitInches          how far the robot may drive (forward and back both count) before
     *                        the estimate is no longer trusted
     */
    public RangeEstimate(double cameraFacingDegrees, double ticksPerInch, double limitInches) {
        this.cameraFacingDegrees = cameraFacingDegrees;
        this.ticksPerInch = ticksPerInch;
        this.limitInches = limitInches;
    }

    /**
     * Call every loop. Returns the range to use, in inches: the camera's own range when it sees
     * the tags, otherwise the estimate, or NaN when there is no trustworthy range.
     *   cameraRange, cameraBearing  the camera's reading now, or NaN without a usable one
     *   headingDegrees              the IMU heading, clockwise positive (Heading.Hub.degrees())
     *   forwardTicks                the average of the two drive encoders, forward positive
     */
    public double update(double cameraRange, double cameraBearing, double headingDegrees, double forwardTicks) {
        boolean cameraSees = Double.isFinite(cameraRange) && Double.isFinite(cameraBearing);
        if (!Double.isFinite(headingDegrees) || !Double.isFinite(forwardTicks)) {
            // Without the heading or the encoders the robot's movement is unknown.
            forget();
            return cameraSees ? cameraRange : Double.NaN;
        }
        if (cameraSees) {
            // The camera's bearing is positive to the LEFT; our angles are positive clockwise.
            double towardTags = Math.toRadians(headingDegrees + cameraFacingDegrees - cameraBearing);
            tagX = cameraRange * Math.cos(towardTags);
            tagY = cameraRange * Math.sin(towardTags);
            robot.reset(headingDegrees);
            lastTicks = forwardTicks;
            inchesDriven = 0;
            return cameraRange;
        }
        if (Double.isNaN(tagX)) {
            return Double.NaN;
        }
        double inches = (forwardTicks - lastTicks) / ticksPerInch;
        lastTicks = forwardTicks;
        robot.update(inches, headingDegrees);
        inchesDriven += Math.abs(inches);
        if (inchesDriven > limitInches) {
            forget();
            return Double.NaN;
        }
        return Math.hypot(tagX - robot.x, tagY - robot.y);
    }

    /** Drop the estimate, for example when the drivers choose a different target. */
    public void forget() {
        tagX = Double.NaN;
        tagY = Double.NaN;
    }
}
