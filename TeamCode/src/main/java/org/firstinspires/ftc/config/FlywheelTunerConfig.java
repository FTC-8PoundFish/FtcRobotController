package org.firstinspires.ftc.config;

import com.acmerobotics.dashboard.config.Config;

/*
 * Live tunables for the FlywheelTuner TeleOp. Change them on FTC Dashboard
 * (http://192.168.43.1:8080/dash) under "FlywheelTunerConfig"; they apply right away.
 *
 * Tuning steps:
 *   1. Hold B (full power) until the velocity stops rising, note "max velocity" and set
 *      F to the suggested 32767 / max.
 *   2. Set P = 0 and run the launcher (A): with F right, the speed should sit close to TARGET.
 *   3. Raise P (start around 0.1 * F) and fire 4 balls (hold right bumper). Watch the graph:
 *      raise P until recovery is fast; back off if it overshoots or oscillates.
 */
@Config
public class FlywheelTunerConfig {
    // Velocity PIDF for the launcher motor, tuned with this OpMode (Dec 2026): idle holds the
    // target, 4-ball burst recovers in ~0.4-0.5 s, all 4 balls scored. The other OpModes use the
    // same values from TurretConfig.launcherPidf(); the old (40, 0, 0, 12.5) idled ~50 ticks/s
    // below its target.
    // P = 80 gave no faster recovery (motor already at full power in the dip) and a noisier idle.
    public static double P = 60;
    public static double I = 0;
    public static double D = 0;
    // 32767 / 2480 (max velocity) = 13.21; 13.5 removes the remaining offset below target.
    public static double F = 13.5;

    // Launcher target (ticks/s) and the "at speed" band, same meaning as TurretConfig.
    // 1350 is about what the old PIDF really ran at with its 1398 target; 1398 also scored all
    // 4 with P = 60, but with P = 80 one ball overshot.
    public static double TARGET_VELOCITY = 1350;
    public static double GAP = 55;

    // Feeding while right bumper is held: windmill (pollen path) and intake both run at
    // FEED_POWER. With GATE_FEED on, both only run while the launcher is within GAP of the
    // target (pause during recovery), like the proposed fix.
    public static double FEED_POWER = 1.0;
    public static boolean GATE_FEED = false;
}
