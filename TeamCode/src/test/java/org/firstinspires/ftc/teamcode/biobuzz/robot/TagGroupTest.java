package org.firstinspires.ftc.teamcode.biobuzz.robot;

import org.junit.Test;
import static org.junit.Assert.*;

/** Which of the alliance's two tag groups the camera aims at. */
public class TagGroupTest {
    static final String[] BOTH = {"RED SCORING", "RED AUDIENCE"};

    @Test
    public void bothInViewAimsAtTheHigherScore() {
        assertEquals(1, TagCamera.pickGroup("RED", BOTH, new double[]{-1, 1}, null));
        assertEquals(0, TagCamera.pickGroup("RED", BOTH, new double[]{1, -1}, null));
    }

    @Test
    public void oneInViewAimsAtIt() {
        assertEquals(0, TagCamera.pickGroup("RED", new String[]{"RED SCORING"}, new double[]{-1}, null));
        assertEquals("nothing in view", -1, TagCamera.pickGroup("RED", new String[0], new double[0], null));
    }

    @Test
    public void otherAllianceIsIgnored() {
        String[] names = {"BLUE SCORING", "RED AUDIENCE", "BLUE AUDIENCE"};
        assertEquals(1, TagCamera.pickGroup("RED", names, new double[]{1, -1, 0.5}, null));
        assertEquals(0, TagCamera.pickGroup("BLUE", names, new double[]{1, -1, 0.5}, null));
        assertEquals("no alliance picked", -1, TagCamera.pickGroup("UNSET", names, new double[]{1, -1, 0.5}, null));
    }

    @Test
    public void lockedGroupStaysWhileAHeld() {
        // Locked on the group that scores lower: it stays, even with the other one in view.
        assertEquals(0, TagCamera.pickGroup("RED", BOTH, new double[]{-1, 1}, "RED SCORING"));
        // Locked group out of view: no jump to the other group.
        assertEquals(-1, TagCamera.pickGroup("RED", new String[]{"RED AUDIENCE"}, new double[]{1}, "RED SCORING"));
        // Back in view: aims at it again.
        assertEquals(1, TagCamera.pickGroup("RED", new String[]{"RED AUDIENCE", "RED SCORING"},
                new double[]{1, -1}, "RED SCORING"));
    }

    // ---- A pretend field. World axes: x right, y away from the robot's start, z up (inches). ----

    /** What the camera reports for a tag group: uprightness, from its position and bottom-edge direction. */
    static double seen(double[] camera, double headingDegrees, double tiltDegrees, double[] tag, double[] bottom) {
        double h = Math.toRadians(headingDegrees);
        double t = Math.toRadians(tiltDegrees);
        // Camera axes in the world. Heading turns left for positive degrees; tilt looks up.
        double[] right = {Math.cos(h), -Math.sin(h), 0};
        double[] level = {Math.sin(h), Math.cos(h), 0};
        double[] forward = {level[0] * Math.cos(t), level[1] * Math.cos(t), Math.sin(t)};
        double[] down = {level[0] * Math.sin(t), level[1] * Math.sin(t), -Math.cos(t)};
        double[] p = {tag[0] - camera[0], tag[1] - camera[1], tag[2] - camera[2]};
        return TagCamera.uprightness(dot(p, right), dot(p, down), dot(p, forward),
                dot(bottom, right), dot(bottom, down), dot(bottom, forward));
    }

    static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    /** The hive tipped by tipDegrees (our side up for positive), pivoting at y = 60, 44 in up. */
    static double[][] hive(double tipDegrees) {
        double k = Math.toRadians(tipDegrees);
        double reach = 18;   // cell centre to pivot
        double below = 6;    // tags sit below the cell centre line
        // Our cell is nearer the robot (y < 60); its tags' bottom edge points toward the middle (+y).
        double[] ours = {0, 60 - reach * Math.cos(k) + below * Math.sin(k), 44 + reach * Math.sin(k) - below * Math.cos(k)};
        double[] oursBottom = {0, Math.cos(k), -Math.sin(k)};
        double[] far = {0, 60 + reach * Math.cos(k) + below * Math.sin(k), 44 - reach * Math.sin(k) - below * Math.cos(k)};
        double[] farBottom = {0, -Math.cos(k), Math.sin(k)};
        return new double[][]{ours, oursBottom, far, farBottom};
    }

    @Test
    public void ourSideWinsForAnyTiltHeadingOrHiveTip() {
        // Turned in place up to 75 degrees either way. Past about 35 degrees the hive is off the
        // edge of the picture, so these check the math rather than a real view.
        for (double tilt : new double[]{0, 30, 45}) {
            for (double heading : new double[]{-75, -60, -45, -20, 0, 20, 45, 60, 75}) {
                for (double tip : new double[]{-15, 0, 15}) {
                    for (double fromWall : new double[]{0, 10}) {
                        double[] camera = {fromWall - 5, 10 + fromWall, 8};
                        double[][] h = hive(tip);
                        double ours = seen(camera, heading, tilt, h[0], h[1]);
                        double far = seen(camera, heading, tilt, h[2], h[3]);
                        String at = "tilt " + tilt + " heading " + heading + " tip " + tip;
                        assertTrue(at + ": ours looks right side up " + ours, ours > 0);
                        assertTrue(at + ": far looks upside down " + far, far < 0);
                        assertEquals(at, 1, TagCamera.pickGroup("RED", new String[]{"RED SCORING", "RED AUDIENCE"},
                                new double[]{far, ours}, null));
                    }
                }
            }
        }
    }

    /** The robot 40 in from our cell, around to one side by offsetDegrees, facing the cell. */
    static double[] offsetSideways(double tip, double offsetDegrees, double tilt) {
        double[][] h = hive(tip);
        double o = Math.toRadians(offsetDegrees);
        double[] camera = {h[0][0] + 40 * Math.sin(o), h[0][1] - 40 * Math.cos(o), 8};
        double heading = Math.toDegrees(Math.atan2(h[0][0] - camera[0], h[0][1] - camera[1]));
        return new double[]{seen(camera, heading, tilt, h[0], h[1]), seen(camera, heading, tilt, h[2], h[3])};
    }

    @Test
    public void ourSideWinsOffToOneSide() {
        for (double tilt : new double[]{0, 30, 45}) {
            for (double offset : new double[]{-75, -60, -45, -20, 0, 20, 45, 60, 75}) {
                // Our side level or tipped up, where the drivers shoot from: our side wins out to 75 degrees.
                for (double tip : new double[]{0, 15}) {
                    double[] score = offsetSideways(tip, offset, tilt);
                    assertTrue("tilt " + tilt + " offset " + offset + " tip " + tip, score[0] > score[1]);
                }
                // Our side tipped DOWN 15 degrees: it still wins out to 60 degrees, but only just
                // (scores near 0.05), and at 75 degrees the far group wins. Drivers should not shoot from there.
                if (Math.abs(offset) <= 60) {
                    double[] score = offsetSideways(-15, offset, tilt);
                    assertTrue("tilt " + tilt + " offset " + offset + " tip -15", score[0] > score[1]);
                }
            }
        }
    }

    @Test
    public void fromTheOtherSideTheOtherGroupWins() {
        // Robot past the hive, turned round to face it: now the far cell is on its side.
        double[][] h = hive(0);
        double[] camera = {0, 110, 8};
        for (double tilt : new double[]{0, 30, 45}) {
            assertTrue(seen(camera, 180, tilt, h[2], h[3]) > 0);
            assertTrue(seen(camera, 180, tilt, h[0], h[1]) < 0);
        }
    }

    @Test
    public void tagOnAWallLooksRightSideUp() {
        // The practice sheet: a tag on a wall ahead with its bottom edge pointing down.
        assertTrue(seen(new double[]{0, 0, 8}, 0, 30, new double[]{0, 40, 50}, new double[]{0, 0, -1}) > 0.9);
    }
}
