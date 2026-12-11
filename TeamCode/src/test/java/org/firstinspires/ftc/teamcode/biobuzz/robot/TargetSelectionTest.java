package org.firstinspires.ftc.teamcode.biobuzz.robot;

import org.junit.Test;
import static org.junit.Assert.*;

public class TargetSelectionTest {
    static void release(TargetSelection s) { s.update(false, false); }
    @Test
    public void selectionRequiresExplicitChoiceAndNewPresses() {
        for (boolean red : new boolean[]{true, false}) {
            TargetSelection s = new TargetSelection();
            assertTrue("explicit initial selection", !s.ready() && s.targetName().equals("UNSET"));
            s.update(red, !red);
            assertTrue("alliance alone is enough", s.ready());
            assertEquals(red ? "RED" : "BLUE", s.targetName());
            s.lockAlliance(); release(s);
            s.update(!red, red);
            assertEquals("alliance locked", red ? "RED" : "BLUE", s.allianceLabel());
        }
        TargetSelection s = new TargetSelection();
        s.update(true, true);
        assertTrue("contradictory directions ignored", !s.ready());
        release(s); s.update(true, false);
        assertEquals("RED", s.targetName());
        s.update(false, false); s.update(false, true);
        assertEquals("a new press changes it before Start", "BLUE", s.targetName());
        s = new TargetSelection();
        s.update(true, false);
        s.update(true, false);
        release(s); s.lockAlliance(); s.update(false, true);
        assertEquals("chosen before start stays", "RED", s.targetName());
        s = new TargetSelection();
        s.lockAlliance(); s.update(false, true);
        assertEquals("unselected start can still choose", "BLUE", s.targetName());
        release(s); s.update(true, false);
        assertEquals("first choice after start locks", "BLUE", s.allianceLabel());
    }

    @Test
    public void teleOpStartsFromAutonomousChoice() {
        TargetSelection auto = new TargetSelection();
        auto.update(false, true);
        auto.saveForTeleOp();
        TargetSelection teleOp = new TargetSelection();
        teleOp.restoreFromAuto();
        assertEquals("BLUE", teleOp.targetName());
    }
}
