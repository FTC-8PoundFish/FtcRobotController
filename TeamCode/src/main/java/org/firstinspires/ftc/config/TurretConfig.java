package org.firstinspires.ftc.config;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/*
 * Tunables for AutoShootRED / AutoShootBLUE (AutoShootBASE). Tune them live from FTC Dashboard
 * (http://192.168.43.1:8080/dash) under "SecondConfig". Its launcher speeds are in
 * LauncherConfig (secondLauncherTargetVelocity, secondLauncherGap).
 *
 * Lives outside the teamcode package, like the other config classes.
 */
@Config
public class TurretConfig {
    // Launcher velocity PIDF used by every OpMode (tuned with FlywheelTuner, Dec 2026). Read when
    // INIT is pressed. The old (40, 0, 0, 12.5) ran ~50 ticks/s below its target, so all the
    // launcher targets were lowered by ~50 when switching: the real speeds stay about the same.
    public static double LAUNCHER_P = 60;
    public static double LAUNCHER_I = 0;
    public static double LAUNCHER_D = 0;
    public static double LAUNCHER_F = 13.5;

    public static PIDFCoefficients launcherPidf() {
        return new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F);
    }

    // Launcher targets (ticks/s), each ~50 below its value with the old PIDF
    // (1398, 1438, 1390, 1388).
    public static int TurretVelocity = 1370;
    public static int DriveVelocity = 1388;

    public static int TurretAutoSecondVelocity = 1340;

    public static int TurretAutoFirstVelocity = 1338;
    public static double BlockerBase = 0.13;
    public static double BlockerOpen = 0.34;
    public static double TURRET_BASE = 0.47;
    public static int TurretGap = 55;
    public static double windmillSpeed = 0.4;
    public static double TURRET_MIN = 0.31;
    public static double TURRET_MAX = 0.65;
    public static double MaxBlockerWaitTime = 5000;
    // How many inches AutoShootSecond and the garden autos drive forward from startPose to
    // shootPose. Read when INIT is pressed. (Moved here from LauncherConfig.)
    public static int forward = 0;
}
