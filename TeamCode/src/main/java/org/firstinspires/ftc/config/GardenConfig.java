package org.firstinspires.ftc.config;

import com.acmerobotics.dashboard.config.Config;

/*
 * Tunables for AutoShootGarden. Tune them live from FTC Dashboard
 * (http://192.168.43.1:8080/dash) under "GardenConfig".
 *
 * Lives outside the teamcode package so Sloth doesn't load a second copy of it; otherwise
 * dashboard edits land in a copy the running OpMode never reads.
 */
@Config
public class GardenConfig {
    // Heading (degrees) at shootPose. Read when INIT is pressed.
    public static int SHOOT_HEADING = 0;

    // Where AutoShootGarden parks (inches). Read when INIT is pressed.
    public static double GARDEN_PARK_X = 64;
    public static double GARDEN_PARK_Y = 3;

    // After driving into the garden, rock back and forth to shake balls into the intake
    // (like holding x in DriveTest). Each rock backs up GARDEN_JIGGLE_INCHES and returns.
    public static double GARDEN_JIGGLE_INCHES = 3;
    public static int GARDEN_JIGGLE_TIMES = 3;
    // Max time for each half of a rock, in case the robot can't quite reach the end.
    public static int GARDEN_JIGGLE_HALF_MS = 400;
    // gardenPose is past the wall, so the robot may never "finish" toGarden; start the
    // jiggle after this long regardless.
    public static int GARDEN_DRIVE_MAX_MS = 2500;
    // AutoShootFirstTRUE: when parking from the garden at 14s, drive up to this y first to
    // get around the middle garden, then go to park. Read at the 14s mark.
    public static double GARDEN_AROUND_Y = 15;

    // Twice_The_Fun: where it drives from the garden for the second shot (inches, degrees).
    // Read when INIT is pressed.
    public static double SECOND_POSE_X = 32;
    public static double SECOND_POSE_Y = 40;
    public static double SECOND_POSE_HEADING = 232;

    // Twice_The_Fun late hive check: if the hive looked fine while shooting, at 14s drive to
    // this pose (heading 315 = 45 degrees right) and look for hive tags 34-41 for up to
    // CHECK_LOOK_MS. Seeing at least CHECK_MIN_TAGS different tags = hive still standing, so
    // park; otherwise it tipped late, so go for the second shot. CHECK_DRIVE_MAX_MS caps the
    // drive there. The pose is read when INIT is pressed.
    public static double CHECK_POSE_X = 130;
    public static double CHECK_POSE_Y = 15;
    public static double CHECK_POSE_HEADING = 315;
    public static int CHECK_DRIVE_MAX_MS = 2000;
    public static int CHECK_LOOK_MS = 1000;
    public static int CHECK_MIN_TAGS = 1;

    // Hive tip detection (SingleShot, Twice_The_Fun): if a tag 34-41 was seen before shooting,
    // and after the blocker opens it disappears or its tx/ty moves more than TIP_ANGLE_DEG,
    // for at least TIP_CONFIRM_MS in a row, the hive has tipped: go to the garden right away.
    public static double TIP_ANGLE_DEG = 5;
    public static int TIP_CONFIRM_MS = 300;
}
