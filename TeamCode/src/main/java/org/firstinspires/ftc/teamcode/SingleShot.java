package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Garden auto (see GardenAutoBase), then park right away at 14s instead of going to the
 * second pose to shoot again.
 */
@Autonomous(name = "SingleShot", group = "OpMode")
public class SingleShot extends GardenAutoBase {
    private boolean kaboom = false;

    @Override
    protected void afterGarden(long elapsed) {
        if (!kaboom && elapsed > 14_000) {
            kaboom = true;
            phase = "parking";
            switchTo(parkAroundGarden());  // GardenAutoBase: around the middle garden, then park
        }
    }
}
