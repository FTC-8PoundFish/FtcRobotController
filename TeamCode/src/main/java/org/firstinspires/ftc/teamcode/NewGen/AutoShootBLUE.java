package org.firstinspires.ftc.teamcode.NewGen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.AutoShootSecond;

/*
 * AutoShootBASE, waiting for a blue AprilTag (38-45) before shooting.
 */
//@Autonomous(name = "AutoShootBLUE - NewGen", group = "OpMode")
public class AutoShootBLUE extends AutoShootSecond {
    @Override
    protected String allianceName() {
        return "blue";
    }

    @Override
    protected boolean isOurTag(int id) {
        return id >= BLUE_TAG_MIN && id <= BLUE_TAG_MAX;
    }
}
