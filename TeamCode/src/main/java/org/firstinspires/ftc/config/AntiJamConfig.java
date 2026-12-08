package org.firstinspires.ftc.config;

import com.acmerobotics.dashboard.config.Config;

/*
 * Intake anti-jam tunables, shared by TrueDriveAntiJam and AutoShootSecondAntiJam.
 * Tune them live from FTC Dashboard (http://192.168.43.1:8080/dash) under "AntiJamConfig".
 *
 * While the intake runs forward: after INTAKE_SPINUP_MS (the start-up current spike), if the
 * motor goes over INTAKE_JAM_AMPS, reverse it for INTAKE_UNJAM_REVERSE_MS, then go forward
 * again (with a fresh spin-up period), repeating until the jam clears.
 *
 * Lives outside the teamcode package, like the other config classes.
 */
@Config
public class AntiJamConfig {
    // Over this current = jammed. Applied to the motor's current alert at INIT, so a dashboard
    // change takes effect the next time the OpMode is initialized.
    public static double INTAKE_JAM_AMPS = 7;
    // Ignore over-current for this long after the intake starts (or restarts) forward.
    public static long INTAKE_SPINUP_MS = 600;
    // How long to reverse when a jam is detected.
    public static long INTAKE_UNJAM_REVERSE_MS = 300;
}
