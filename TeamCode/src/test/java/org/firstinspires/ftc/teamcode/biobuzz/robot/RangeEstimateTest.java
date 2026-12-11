package org.firstinspires.ftc.teamcode.biobuzz.robot;

import org.junit.Test;
import static org.junit.Assert.*;

public class RangeEstimateTest {
    // 10 ticks per inch keeps the numbers easy to read. The limit is 12 inches.
    static RangeEstimate camera(double facingDegrees) {
        return new RangeEstimate(facingDegrees, 10, 12);
    }

    static final double NO = Double.NaN;

    @Test
    public void usesTheCameraWhenItSeesTheTags() {
        RangeEstimate e = camera(0);
        assertTrue("nothing seen yet", Double.isNaN(e.update(NO, NO, 0, 0)));
        assertEquals(60, e.update(60, 0, 0, 0), 1e-9);
    }

    @Test
    public void drivingStraightTowardAndAway() {
        RangeEstimate e = camera(0);
        e.update(60, 0, 0, 0);
        assertEquals("5 in toward", 55, e.update(NO, NO, 0, 50), 1e-9);
        assertEquals("10 in toward", 50, e.update(NO, NO, 0, 100), 1e-9);
        RangeEstimate away = camera(0);
        away.update(60, 0, 0, 0);
        assertEquals("10 in away", 70, away.update(NO, NO, 0, -100), 1e-9);
    }

    @Test
    public void cameraOnTheBackOfTheRobot() {
        RangeEstimate e = camera(180);
        e.update(60, 0, 0, 0);
        assertEquals("driving forward moves away from tags behind", 70, e.update(NO, NO, 0, 100), 1e-9);
    }

    @Test
    public void drivingAtAnAngleToTheTags() {
        // Bearing +60 is 60 degrees to the left. Law of cosines: sqrt(3600 + 100 - 1200 cos 60).
        RangeEstimate e = camera(0);
        e.update(60, 60, 0, 0);
        assertEquals(Math.sqrt(3100), e.update(NO, NO, 0, 100), 1e-9);
        // Tags straight to the left: driving 10 in forward goes past them.
        RangeEstimate side = camera(0);
        side.update(60, 90, 0, 0);
        assertEquals(Math.sqrt(3700), side.update(NO, NO, 0, 100), 1e-9);
    }

    @Test
    public void turningInPlaceKeepsTheRange() {
        RangeEstimate e = camera(0);
        e.update(60, 0, 170, 0);
        assertEquals(60, e.update(NO, NO, -170, 0), 1e-9);
        assertEquals(60, e.update(NO, NO, 80, 0), 1e-9);
        // Now facing 90 degrees right of the tags, driving forward goes sideways past them.
        assertEquals(Math.sqrt(3700), e.update(NO, NO, 80, 100), 1e-9);
    }

    @Test
    public void givesUpAfterTheLimitAndWithoutAHeading() {
        RangeEstimate e = camera(0);
        e.update(60, 0, 0, 0);
        assertEquals(54, e.update(NO, NO, 0, 60), 1e-9);
        assertEquals("6 in forward then 6 in back is 12 in driven", 60, e.update(NO, NO, 0, 0), 1e-9);
        assertTrue("past 12 in driven", Double.isNaN(e.update(NO, NO, 0, -10)));
        assertTrue("stays forgotten", Double.isNaN(e.update(NO, NO, 0, 0)));
        e.update(60, 0, 0, 0);
        assertTrue("no heading", Double.isNaN(e.update(NO, NO, NO, 0)));
        assertEquals("camera still works without a heading", 55, e.update(55, 0, NO, 0), 1e-9);
        e.update(60, 0, 0, 0);
        e.forget();
        assertTrue("forget drops it", Double.isNaN(e.update(NO, NO, 0, 0)));
    }
}
