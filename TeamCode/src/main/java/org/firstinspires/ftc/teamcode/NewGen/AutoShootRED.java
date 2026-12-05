package org.firstinspires.ftc.teamcode.NewGen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.AutoShootSecond;

/*
 * AutoShootBASE, waiting for a red AprilTag (30-37) before shooting.
 */
//@Autonomous(name = "AutoShootRED - NewGen", group = "OpMode")
public class AutoShootRED extends AutoShootSecond {
    @Override
    protected String allianceName() {
        return "red";
    }

    @Override
    protected boolean isOurTag(int id) {
        return id >= RED_TAG_MIN && id <= RED_TAG_MAX;
    }
}
