package org.firstinspires.ftc.config;

import com.acmerobotics.dashboard.config.Config;

/*
 * Launcher speeds shared by DriveTest, AutoShootFirst and AutoShootBASE. Tune them live
 * from FTC Dashboard (http://192.168.43.1:8080/dash) under "LauncherConfig".
 *
 * The OpModes read these every time they use them, so a change on the dashboard takes
 * effect right away. The feed threshold always follows the target: target - gap.
 *
 * Read the values through the methods below, not the fields: if a field comes back as 0
 * (e.g. a cleared dashboard box), the method falls back to the default.
 */
// @Config commented out: not used by AutoShootSecond, TrueDrive, Twice_The_Fun or SingleShot
// (forward moved to TurretConfig), so it's hidden from FTC Dashboard. Uncomment to tune it again.
//@Config
public class LauncherConfig {
    // ~50 below the old 1423 / 1408, to match the new launcher PIDF (see TurretConfig).
    private static final int DEFAULT_LAUNCHER_TARGET_VELOCITY = 1373;
    private static final int DEFAULT_LAUNCHER_GAP = 55;

    private static final int DEFAULT_AUTO_LAUNCHER_TARGET_VELOCITY = 1358;
    private static final int DEFAULT_AUTO_LAUNCHER_GAP = 55;

    // Launcher speed to shoot at.
    public static int launcherTargetVelocity = DEFAULT_LAUNCHER_TARGET_VELOCITY;
    // Feed only once the launcher is within this much of launcherTargetVelocity.
    public static int launcherGap = DEFAULT_LAUNCHER_GAP;

    public static int autoLauncherTargetVelocity = DEFAULT_AUTO_LAUNCHER_TARGET_VELOCITY;
    // Feed only once the launcher is within this much of launcherTargetVelocity.
    public static int autoLauncherGap = DEFAULT_AUTO_LAUNCHER_GAP;

    // NewGen only: target launcher velocity for nectar. Not wired into any OpMode yet.
    // How many inches AutoShootFirst and AutoShootGarden drive forward from startPose to shootPose.
    // 0 is
    // allowed (shoot from startPose). Read when INIT is pressed.
    public static int forward = 0;

    public static int launcherTargetVelocity() {
        return launcherTargetVelocity != 0
                ? launcherTargetVelocity
                : DEFAULT_LAUNCHER_TARGET_VELOCITY;
    }

    public static int launcherGap() {
        return launcherGap != 0 ? launcherGap : DEFAULT_LAUNCHER_GAP;
    }

    public static int launcherMinVelocity() {
        return launcherTargetVelocity() - launcherGap();
    }

    public static int autoLauncherTargetVelocity() {
        return autoLauncherTargetVelocity != 0
                ? autoLauncherTargetVelocity
                : DEFAULT_AUTO_LAUNCHER_TARGET_VELOCITY;
    }

    public static int autoLauncherGap() {
        return autoLauncherGap != 0 ? autoLauncherGap : DEFAULT_AUTO_LAUNCHER_GAP;
    }

    public static int autoLauncherMinVelocity() {
        return autoLauncherTargetVelocity() - autoLauncherGap();
    }
}
