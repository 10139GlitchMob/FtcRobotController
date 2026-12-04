package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Autonomous(name = "Main Leaving Auto", group = "BIOBUZZ")
@Disabled
public class mainLeavingAuto extends mainTele {

    private enum currentState {
        MOVING,
        STOPPING
    }

    @Override
    public void init() {
    }

    @Override
    public void loop() {
    }
}
