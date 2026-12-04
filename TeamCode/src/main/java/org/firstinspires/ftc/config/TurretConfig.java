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
    public static int TurretVelocity = 1435;
    public static double BlockerBase = 0.17;
    public static double BlockerOpen = 0.35;
    public static double TurretBase = 0.54;
    public static int TurretGap = 40;
    public static double windmillSpeed = 0.4;

    public static double MaxBlockerWaitTime = 10_000;


}
