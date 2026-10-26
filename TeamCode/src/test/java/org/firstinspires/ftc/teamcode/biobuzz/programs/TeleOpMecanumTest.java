package org.firstinspires.ftc.teamcode.biobuzz.programs;

import org.junit.Test;
import static org.junit.Assert.*;

public class TeleOpMecanumTest {
    private static final double E = 1e-9;

    /** A hold that has already captured the given heading at time 0.2. */
    private static TeleOpMecanum.HeadingHold holding(double degrees) {
        TeleOpMecanum.HeadingHold h = new TeleOpMecanum.HeadingHold();
        h.update(0, degrees, false);
        h.update(0.2, degrees, false);
        assertEquals(degrees, h.targetDegrees, E);
        return h;
    }

    @Test public void waitsForTheRobotToStopCoastingBeforeCapturing() {
        TeleOpMecanum.HeadingHold h = new TeleOpMecanum.HeadingHold();
        assertEquals(0, h.update(0, 10, true), E);
        assertEquals(0, h.update(0.1, 20, false), E); // stick released, still coasting
        assertTrue(Double.isNaN(h.targetDegrees));
        assertEquals(0, h.update(0.25, 30, false), E);
        assertTrue(Double.isNaN(h.targetDegrees));
        assertEquals(0, h.update(0.31, 32, false), E); // settled: captures where it stopped
        assertEquals(32, h.targetDegrees, E);
    }

    @Test public void correctsInProportionAndClamps() {
        TeleOpMecanum.HeadingHold h = holding(0);
        assertEquals(-0.10, h.update(0.3, 5, false), E);   // turned clockwise: turn back
        assertEquals(0.20, h.update(0.4, -30, false), E);  // clamped
        assertEquals(0, h.update(0.5, 0.5, false), E);     // within tolerance
    }

    @Test public void takesTheShortWayAcrossPlusMinus180() {
        TeleOpMecanum.HeadingHold h = holding(179);
        assertEquals(-0.04, h.update(0.3, -179, false), E);
    }

    @Test public void turningOrLosingTheImuForgetsTheTarget() {
        TeleOpMecanum.HeadingHold h = holding(0);
        assertEquals(0, h.update(0.3, 40, true), E);
        assertTrue(Double.isNaN(h.targetDegrees));

        h = holding(0);
        assertEquals(0, h.update(0.3, Double.NaN, false), E);
        assertEquals(0, h.update(0.4, 90, false), E); // recovered: settles before holding again
        assertTrue(Double.isNaN(h.targetDegrees));
    }
}
