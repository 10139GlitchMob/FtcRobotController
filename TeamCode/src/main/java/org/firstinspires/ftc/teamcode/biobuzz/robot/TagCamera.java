package org.firstinspires.ftc.teamcode.biobuzz.robot;

import org.firstinspires.ftc.teamcode.biobuzz.settings.*;
import android.util.Size;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

/**
 * Finds the alliance's tag group to aim at and checks freshness, alignment, and the shot range.
 * Each alliance has two tag groups on the hive (FIRST calls them SCORING and AUDIENCE), one on each
 * side of it. We aim at the group on our side of the hive; the drivers go to the side that is tilted up.
 * The tags face down with their bottom edge toward the middle of the field, so our side's tags look
 * right side up to the camera and the far side's look upside down, whatever the camera's tilt.
 * When both are in view the camera picks the one that looks right side up; with one in view it picks that one.
 * While aiming is held the chosen group stays locked, so the robot never swaps groups mid-shot.
 * The OpMode calls update() each loop; turn() suggests power and mayFeed() checks permission.
 * This class owns the camera, but never moves a motor or feeder. Call close() at Stop.
 * Moving hive tags support camera-relative aiming, not fixed field localization.
 */
public final class TagCamera implements AutoCloseable {
    private String targetName = "UNSET";
    // The tag group being aimed at, for example "RED AUDIENCE". Kept only while aiming is held.
    private String lockedGroup;
    // Our side's tags should look right side up to the camera (see the class comment). Check once on a
    // real hive: if Tune Shooter's "group seen" names the cell on the far side, set this to false.
    public static final boolean OUR_SIDE_LOOKS_UPRIGHT = true;
    // Aiming values. These are starting guesses until they have been tried on our robot.
    // TeleOp and autonomous both aim with these, so the robot aims the same way in each.
    // Proportional gain (Kp): power per degree of aiming error.
    // An error of 10 degrees requests 0.15 power before applying the power limits.
    public static final double TURN_PROPORTIONAL_GAIN = 0.015;
    public static final double MAXIMUM_TURN_POWER = 0.30;
    public static final double TOLERANCE_DEGREES = 2.0;
    // Aiming bearing measured with our shooter lined up with the cell.
    public static final double OFFSET_DEGREES = -10.0;
    // Which way the camera points, in degrees clockwise from the robot's front (the intake end):
    // 0 if it looks out the front, 180 if it looks out the back. Only TeleOp's range estimate uses it.
    // To check: open TuneShooter with a tag in view and drive forward a little. If the range
    // gets SHORTER the camera looks out the front (0); if it gets LONGER it looks out the back (180).
    public static final double CAMERA_FACING_DEGREES = 0;
    // The bearing must stay inside the tolerance this long before the robot counts as aimed.
    public static final double ALIGNED_SECONDS = 0.3;
    private final AprilTagProcessor tags;
    // Null when "Webcam 1" is missing from the robot configuration, so the robot still drives.
    private final VisionPortal camera;
    public AprilTagClusterDetection target;
    public boolean fresh;
    public boolean aligned;
    // SDK (software development kit) camera values: bearing in degrees.
    // XY range combines sideways X and forward Y distance; it excludes vertical Z.
    // NaN (Not a Number) below means the selected target has no measurement.
    public double bearing;
    public double range;
    public double ageSeconds;
    private final HeldFor onTarget = new HeldFor();

    public TagCamera(HardwareMap map) {
        tags = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES).build();
        camera = openCamera(map, tags);
    }

    private static VisionPortal openCamera(HardwareMap map, AprilTagProcessor tags) {
        WebcamName webcam;
        try {
            webcam = map.get(WebcamName.class, "Webcam 1");
        } catch (IllegalArgumentException missing) {
            // No "Webcam 1" in the configuration. Aiming is off; everything else still works.
            return null;
        }
        return new VisionPortal.Builder().setCamera(webcam)
                // Use the FTC SDK's built-in calibration for the Logitech C270 at 640x480.
                .setCameraResolution(new Size(640, 480)).addProcessor(tags).build();
    }

    /** False when "Webcam 1" is missing from the robot configuration. */
    public boolean present() {
        return camera != null;
    }

    /** The camera's state for the Driver Station, or MISSING when there is no camera. */
    public String cameraStatus() {
        return camera == null ? "MISSING: check Webcam 1 in the configuration" : camera.getCameraState().toString();
    }

    public VisionPortal.CameraState cameraState() {
        return camera == null ? null : camera.getCameraState();
    }

    public float framesPerSecond() {
        return camera == null ? 0 : camera.getFps();
    }

    public void setTarget(String name) {
        if (!targetName.equals(name)) {
            targetName = name;
            lockedGroup = null;
            target = null;
            fresh = false;
            aligned = false;
            onTarget.reset();
            bearing = Double.NaN;
            range = Double.NaN;
        }
    }

    public String targetName() {
        return targetName;
    }

    /** The tag group in view right now, for example "RED AUDIENCE", or "none". */
    public String groupName() {
        return target == null ? "none" : target.metadata.name;
    }

    /** Whether the group in view looks right side up or upside down, for Tune Shooter. */
    public String groupLooks() {
        if (target == null || target.rawPose == null) {
            return "none";
        }
        return uprightness(target) > 0 ? "right side up" : "upside down";
    }

    /** Let the next aim pick our side's group again. Autonomous calls this at each new aim. */
    public void unlockGroup() {
        lockedGroup = null;
    }

    /** Follow the driver's alliance choice, then read the camera. */
    public void update(TargetSelection selection, boolean aimRequested) {
        setTarget(selection.targetName());
        update(aimRequested);
    }

    /**
     * Read the camera now. Alignment dwell runs only while aiming is requested.
     * Letting go of aiming unlocks the group, so the next aim picks again.
     */
    public void update(boolean aimRequested) {
        if (!aimRequested) {
            lockedGroup = null;
        }
        java.util.List<AprilTagClusterDetection> groups = new java.util.ArrayList<>();
        for (AprilTagDetection detection : camera == null ? java.util.Collections.<AprilTagDetection>emptyList()
                : tags.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (cluster.metadata != null && cluster.metadata.name != null && cluster.ftcPose != null
                        && cluster.rawPose != null) {
                    groups.add(cluster);
                }
            }
        }
        String[] names = new String[groups.size()];
        double[] scores = new double[groups.size()];
        for (int i = 0; i < names.length; i++) {
            names[i] = groups.get(i).metadata.name;
            scores[i] = OUR_SIDE_LOOKS_UPRIGHT ? uprightness(groups.get(i)) : -uprightness(groups.get(i));
        }
        int pick = pickGroup(targetName, names, scores, lockedGroup);
        target = pick < 0 ? null : groups.get(pick);
        if (aimRequested && target != null) {
            lockedGroup = target.metadata.name;
        }
        long now = System.nanoTime();
        if (target == null) {
            // No selected cluster was found in the camera's latest results.
            bearing = Double.NaN;
            range = Double.NaN;
            ageSeconds = Double.POSITIVE_INFINITY;
        } else {
            bearing = target.ftcPose.bearing;
            range = target.ftcPose.range;
            // A nanosecond is one billionth of a second.
            ageSeconds = (now - target.frameAcquisitionNanoTime) / 1e9;
        }
        fresh = cameraState() == VisionPortal.CameraState.STREAMING
                && usable(bearing, range, ageSeconds);
        boolean within = aimRequested && fresh && Math.abs(bearing - OFFSET_DEGREES) <= TOLERANCE_DEGREES;
        aligned = onTarget.longEnough(now / 1e9, within, ALIGNED_SECONDS);
    }

    /**
     * Which tag group to aim at: the index into names, or -1 for none.
     * Only the alliance's own groups count. With a group locked, only that group counts, even when
     * the other one is in view, so the robot does not jump to it; -1 then lets the range estimate
     * carry on. With nothing locked, the highest score wins: the group that looks most like our side's.
     */
    static int pickGroup(String alliance, String[] names, double[] scores, String lockedGroup) {
        int best = -1;
        for (int i = 0; i < names.length; i++) {
            if (!names[i].startsWith(alliance + " ")) {
                continue;
            }
            if (lockedGroup != null) {
                if (names[i].equals(lockedGroup)) {
                    return i;
                }
                continue;
            }
            if (best < 0 || scores[i] > scores[best]) {
                best = i;
            }
        }
        return best;
    }

    private static double uprightness(AprilTagClusterDetection group) {
        // rawPose is in the camera's own axes: x right, y down, z forward. Column 1 of R is the
        // direction of the tags' bottom edge (the SDK lays out tag corners with y toward the bottom).
        return uprightness(group.rawPose.x, group.rawPose.y, group.rawPose.z,
                group.rawPose.R.get(0, 1), group.rawPose.R.get(1, 1), group.rawPose.R.get(2, 1));
    }

    /**
     * How right side up a tag looks in the picture: +1 when its bottom edge points straight down the
     * picture, -1 when it points straight up (upside down), 0 when it points sideways.
     * (px, py, pz) is where the tag is and (bx, by, bz) the direction of its bottom edge, both in the
     * camera's axes (x right, y down, z forward). The answer is the same for any camera tilt.
     */
    static double uprightness(double px, double py, double pz, double bx, double by, double bz) {
        if (!(pz > 0)) {
            return 0;
        }
        // Which way the bottom edge runs in the picture: how its two ends project onto the image.
        double across = bx - px * bz / pz;
        double down = by - py * bz / pz;
        double length = Math.hypot(across, down);
        return length > 0 ? down / length : 0;
    }

    /** True when a camera reading is a real, recent measurement (at most a quarter second old). */
    static boolean usable(double bearing, double range, double ageSeconds) {
        return Double.isFinite(bearing) && Double.isFinite(range) && range > 0
                && Double.isFinite(ageSeconds) && ageSeconds >= 0 && ageSeconds <= 0.25;
    }

    /** Turn power that brings a camera bearing to the goal bearing: error times gain, then limited. */
    public static double turnPower(double bearingDegrees, double goalDegrees) {
        if (!Double.isFinite(bearingDegrees) || !Double.isFinite(goalDegrees)) {
            return 0;
        }
        // arcadeDrive: positive rotate turns right. The camera's positive bearing is to the left.
        double errorDegrees = bearingDegrees - goalDegrees;
        // Hold still while the bearing is inside the alignment window.
        if (Math.abs(errorDegrees) <= TOLERANCE_DEGREES) {
            return 0;
        }
        double requestedPower = -errorDegrees * TURN_PROPORTIONAL_GAIN;
        double magnitude = Math.max(Math.abs(requestedPower), Drive.MINIMUM_PIVOT_POWER);
        return Math.copySign(Math.min(magnitude, MAXIMUM_TURN_POWER), requestedPower);
    }

    /** Turn power toward the selected target, or zero when it cannot be seen or motion is off. */
    public double turn() {
        if (!StarterRobot.MOTION_ENABLED || !fresh) {
            return 0;
        }
        return turnPower(bearing, OFFSET_DEGREES);
    }

    /** Whether camera alignment permits an autonomous shot. The caller checks launcher speed. */
    public boolean mayFeed() {
        // Our measured table knows which ranges we can shoot from. An empty table allows none.
        return StarterRobot.MOTION_ENABLED && StarterRobot.FEED_ENABLED && aligned
                && ShooterCalibration.covers(range);
    }

    @Override
    public void close() {
        if (camera != null) {
            camera.close();
        }
    }
}
