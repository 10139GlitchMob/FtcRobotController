package org.firstinspires.ftc.teamcode.biobuzz.robot;

import org.junit.Test;
import static org.junit.Assert.*;

public class DriveTest {
    @Test
    public void distanceTargetsAreRelativeAndBothWheelsMustSettle() {
        TestHardware.Motor left = new TestHardware.Motor();
        TestHardware.Motor right = new TestHardware.Motor();
        left.position = 700;
        right.position = -300;
        Drive drive = new Drive(TestHardware.robot(left, right), new TestHardware.FakeHeading());

        drive.driveInches(24, 0);
        int travelTicks = (int) Math.round(24 * Drive.TICKS_PER_INCH);
        assertEquals(700 + travelTicks, drive.leftTargetTicks());
        assertEquals(-300 + travelTicks, drive.rightTargetTicks());
        assertEquals(Drive.Result.RUNNING, drive.update(0.1));
        assertEquals(0.4, left.power, 0);
        assertEquals(0.4, right.power, 0);

        left.position = drive.leftTargetTicks();
        right.position = drive.rightTargetTicks() - 100;
        drive.update(0.2);
        assertEquals(Drive.Result.RUNNING, drive.update(0.5));
        assertTrue(right.power > 0);

        right.position = drive.rightTargetTicks();
        assertEquals(Drive.Result.RUNNING, drive.update(0.6));
        assertEquals(Drive.Result.DONE, drive.update(0.9));
        assertEquals(0, left.power, 0);
        assertEquals(0, right.power, 0);
    }

    @Test
    public void recordedOvershootsRequestReverseAndFaultAtFourSeconds() {
        int[][] recordedCounts = {{1924, 1884}, {2005, 1947}, {1950, 1970}};
        for (int[] counts : recordedCounts) {
            TestHardware.Motor left = new TestHardware.Motor();
            TestHardware.Motor right = new TestHardware.Motor();
            Drive drive = new Drive(TestHardware.robot(left, right), new TestHardware.FakeHeading());
            drive.driveInches(24, 0);

            // Supply each recorded pair just before the time limit.
            left.position = counts[0];
            right.position = counts[1];
            assertEquals(Drive.Result.RUNNING, drive.update(3.9));
            assertTrue("Overshoot should request reverse on both wheels", left.power < 0 && right.power < 0);
            assertEquals(Drive.Result.FAULT, drive.update(4.0));
            assertTrue(drive.reason().contains("timeout"));
            assertEquals(0, left.power, 0);
            assertEquals(0, right.power, 0);
        }
    }

    @Test
    public void ninetySixInchDriveUsesMorePowerAndHasTenSecondsToSettle() {
        TestHardware.Motor left = new TestHardware.Motor();
        TestHardware.Motor right = new TestHardware.Motor();
        TestHardware.FakeHeading heading = new TestHardware.FakeHeading();
        Drive drive = new Drive(TestHardware.robot(left, right), heading);

        drive.driveInches(96, 0);
        int expectedTicks = (int) Math.round(96 * Drive.TICKS_PER_INCH);
        assertEquals(expectedTicks, drive.leftTargetTicks());
        assertEquals(expectedTicks, drive.rightTargetTicks());
        assertEquals(Drive.Result.RUNNING, drive.update(4));
        assertEquals(0.8, left.power, 0);
        assertEquals(0.8, right.power, 0);

        left.position = expectedTicks;
        right.position = expectedTicks;
        heading.value = 5;
        assertEquals(Drive.Result.RUNNING, drive.update(9));
        assertEquals(0, left.power, 0);
        assertEquals(0, right.power, 0);
        assertEquals(Drive.Result.DONE, drive.update(9.25));

        drive.driveInches(-96, 10);
        assertEquals(Drive.Result.RUNNING, drive.update(19.9));
        assertEquals(-0.8, left.power, 0);
        assertEquals(Drive.Result.FAULT, drive.update(20));
        assertTrue(drive.reason().startsWith("Drive timeout"));
        assertEquals(0, left.power, 0);
        assertEquals(0, right.power, 0);

        drive.turnDegrees(-90, 21);
        assertEquals(Drive.Result.RUNNING, drive.update(21.1));
        double turnPower = Drive.AUTOMATIC_TURN_POWER;
        assertEquals(-turnPower, left.power, 1e-9);
        assertEquals(turnPower, right.power, 1e-9);
        assertEquals(Drive.Result.FAULT, drive.update(25));
        assertTrue(drive.reason().startsWith("Turn timeout"));
    }

    @Test
    public void longDriveThatStopsJustPastItsTargetFinishesWithoutTimingOut() {
        TestHardware.Motor left = new TestHardware.Motor();
        TestHardware.Motor right = new TestHardware.Motor();
        Drive drive = new Drive(TestHardware.robot(left, right), new TestHardware.FakeHeading());
        drive.driveInches(96, 0);
        assertEquals(Drive.Result.RUNNING, drive.update(1));

        // The robot coasts 1.5 in past and sits there. The small correction still gets enough power to move.
        int overshootTicks = (int) Math.round(1.5 * Drive.TICKS_PER_INCH);
        left.position = drive.leftTargetTicks() + overshootTicks;
        right.position = drive.rightTargetTicks() + overshootTicks;
        assertEquals(Drive.Result.RUNNING, drive.update(5));
        assertEquals(-Drive.MINIMUM_DRIVE_POWER, left.power, 1e-9);
        assertEquals(-Drive.MINIMUM_DRIVE_POWER, right.power, 1e-9);
        assertEquals(Drive.Result.RUNNING, drive.update(5.2));
        assertEquals(Drive.Result.RUNNING, drive.update(5.4));
        assertEquals(Drive.Result.DONE, drive.update(5.6));
        assertEquals(0, left.power, 0);
        assertEquals(0, right.power, 0);
    }

    @Test
    public void driveStoppedWellShortKeepsPushingAndMovingDriveDoesNotFinishEarly() {
        TestHardware.Motor left = new TestHardware.Motor();
        TestHardware.Motor right = new TestHardware.Motor();
        Drive drive = new Drive(TestHardware.robot(left, right), new TestHardware.FakeHeading());
        drive.driveInches(48, 0);

        // Stopped 5 in short: too far to call done, so it keeps pushing forward.
        int shortTicks = (int) Math.round(5 * Drive.TICKS_PER_INCH);
        left.position = drive.leftTargetTicks() - shortTicks;
        right.position = drive.rightTargetTicks() - shortTicks;
        for (double t = 1; t < 2; t += 0.1) {
            assertEquals(Drive.Result.RUNNING, drive.update(t));
        }
        assertEquals(5 * Drive.DISTANCE_PROPORTIONAL_GAIN, left.power, 0.01);

        // Rolling through the last inch and a half at a steady speed does not count as stopped.
        left.position = drive.leftTargetTicks() - 70;
        right.position = drive.rightTargetTicks() - 70;
        for (double t = 3; t < 3.4; t += 0.02) {
            assertEquals(Drive.Result.RUNNING, drive.update(t));
            left.position += 1;
            right.position += 1;
        }
    }

    @Test
    public void turnCorrectsSmallErrorsAndCutsPowerInsideTolerance() {
        TestHardware.Motor left = new TestHardware.Motor();
        TestHardware.Motor right = new TestHardware.Motor();
        TestHardware.FakeHeading heading = new TestHardware.FakeHeading();
        Drive drive = new Drive(TestHardware.robot(left, right), heading);
        double expectedPower = Drive.MINIMUM_PIVOT_POWER;
        drive.turnDegrees(90, 0);

        heading.value = 86.9;
        drive.update(0.1);
        assertEquals(expectedPower, left.power, 1e-9);
        assertEquals(-expectedPower, right.power, 1e-9);

        heading.value = 93.1;
        drive.update(0.2);
        assertEquals(-expectedPower, left.power, 1e-9);
        assertEquals(expectedPower, right.power, 1e-9);

        heading.value = 89;
        assertEquals(Drive.Result.RUNNING, drive.update(0.3));
        assertEquals(0, left.power, 0);
        assertEquals(0, right.power, 0);
        assertEquals(Drive.Result.DONE, drive.update(0.6));
    }

    @Test
    public void turnsUseHeadingAndSensorLossStopsMotion() {
        TestHardware.Motor l=new TestHardware.Motor(),r=new TestHardware.Motor();TestHardware.FakeHeading h=new TestHardware.FakeHeading();
        Drive d=new Drive(TestHardware.robot(l,r),h);
        d.turnDegrees(90,0);d.update(.1);assertTrue(l.power>0&&r.power<0);
        // Encoders alone cannot complete an IMU turn.
        l.position=500;r.position=-500;assertTrue(d.update(.2)==Drive.Result.RUNNING);
        h.value=90;d.update(.3);assertTrue(d.update(.6)==Drive.Result.DONE&&l.power==0&&r.power==0);
        h.value=179;d.turnDegrees(5,1);h.value=-179;d.update(1.1);assertTrue(l.power>0&&r.power<0);
        d.stop();h.value=0;d.driveInches(12,2);h.value=5;d.update(2.1);assertTrue(l.power<r.power);
        d.stop();h.value=0;d.driveInches(-12,3);h.value=5;d.update(3.1);assertTrue(l.power<r.power);
        h.value=Double.NaN;assertTrue(d.update(3.2)==Drive.Result.FAULT&&l.power==0&&r.power==0);
        assertTrue(d.reason().contains("IMU"));
        // turnToHeading goes the short way round to an exact heading.
        h.value=170;d.turnToHeading(-170,5);d.update(5.1);assertTrue("short way is clockwise",l.power>0&&r.power<0);
        h.value=-170;d.update(5.2);assertTrue(d.update(5.5)==Drive.Result.DONE&&l.power==0);
    }

    @Test
    public void positionEstimateUsesTravelAndHeading() {
        Heading.Pose pose=new Heading.Pose();pose.reset(0);pose.update(10,0);assertTrue(pose.x==10&&pose.y==0);
        pose.update(0,90);pose.update(5,90);assertTrue(Math.abs(pose.x-10)<1e-8&&Math.abs(pose.y-5)<1e-8);
        assertTrue(Heading.wrap(-358)==2&&Heading.wrap(358)==-2);
    }
}
