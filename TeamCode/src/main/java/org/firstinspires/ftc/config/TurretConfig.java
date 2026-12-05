package org.firstinspires.ftc.config;

import com.acmerobotics.dashboard.config.Config;

/*
 * Tunables for AutoShootRED / AutoShootBLUE (AutoShootBASE). Tune them live from FTC Dashboard
 * (http://192.168.43.1:8080/dash) under "SecondConfig". Its launcher speeds are in
 * LauncherConfig (secondLauncherTargetVelocity, secondLauncherGap).
 *
 * Lives outside the teamcode package, like the other config classes.
 */
@Config
public class TurretConfig {
    public static int TurretVelocity = 1400;

    public static int TurretAutoSecondVelocity = 1388;

    public static int TurretAutoFirstVelocity = 1388;
    public static double BlockerBase = 0.08;
    public static double BlockerOpen = 0.23;
    public static double TURRET_BASE = 0.4639;
    public static int TurretGap = 55;
    public static double windmillSpeed = 0.4;
    public static double TURRET_MIN = 0.31;
    public static double TURRET_MAX = 0.65;
    public static double MaxBlockerWaitTime = 5000;
    // How many inches AutoShootSecond and the garden autos drive forward from startPose to
    // shootPose. Read when INIT is pressed. (Moved here from LauncherConfig.)
    public static int forward = 0;
}
