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
    // Velocity PIDF for the launcher motor (the values every OpMode uses today).
    public static double P = 40;
    public static double I = 0;
    public static double D = 0;
    public static double F = 12.5;

    // Launcher target (ticks/s) and the "at speed" band, same meaning as TurretConfig.
    public static double TARGET_VELOCITY = 1398;
    public static double GAP = 55;

    // Feeding while right bumper is held. With GATE_FEED on, the windmill only runs while the
    // launcher is within GAP of the target (pauses during recovery), like the proposed fix.
    public static double FEED_POWER = 1.0;
    public static boolean GATE_FEED = false;
}
