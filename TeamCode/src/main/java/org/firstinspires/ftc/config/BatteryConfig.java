package org.firstinspires.ftc.config;

import com.acmerobotics.dashboard.config.Config;

/*
 * Low-battery warning (BatteryCheck), tunable on FTC Dashboard under "BatteryConfig".
 *
 * Below about 12 V the launcher can't hold its target: in the Dec 2026 tests an 11.9 V battery
 * ran ~40 ticks/s under target, took ~0.95 s to recover after a burst and scored 2-3 of 4; a
 * fresh 13.6 V battery held target, recovered in ~0.5 s and scored 4 of 4.
 */
@Config
public class BatteryConfig {
    // Warn when the battery is below this (volts).
    public static double LOW_BATTERY_VOLTS = 12.0;
    // The battery sags while motors draw current, so while running the check uses the highest
    // reading over this many seconds: a short dip under load doesn't trigger the warning.
    public static double SAG_WINDOW_SEC = 3.0;
}
