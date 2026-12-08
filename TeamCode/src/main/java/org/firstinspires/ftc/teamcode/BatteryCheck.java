package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.config.BatteryConfig.LOW_BATTERY_VOLTS;
import static org.firstinspires.ftc.config.BatteryConfig.SAG_WINDOW_SEC;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayDeque;
import java.util.List;

/*
 * Battery voltage check with a big Driver Station warning when it's below
 * BatteryConfig.LOW_BATTERY_VOLTS (12 V): a low battery makes the launcher shoot short.
 *
 * Call report(telemetry, ...) first thing in init_loop() and loop(), so the warning is at the
 * top of the screen. While running, the battery sags under load (a 13.6 V battery dipped to
 * 12.1 V during a 4-ball burst), so the check uses the highest reading over the last
 * SAG_WINDOW_SEC seconds instead of the instant value.
 */
public class BatteryCheck {
    // Each voltage read is a hub command, so only read this often.
    private static final double READ_INTERVAL_SEC = 0.25;

    private final List<VoltageSensor> sensors;
    private final ElapsedTime clock = new ElapsedTime();
    private final ArrayDeque<double[]> recent = new ArrayDeque<>();  // {seconds, volts}
    private double lastReadSec = -1;
    private boolean alerted = false;  // spoken / rumbled once per OpMode run

    public BatteryCheck(HardwareMap hardwareMap) {
        sensors = hardwareMap.getAll(VoltageSensor.class);
    }

    // Lowest reading across the hubs right now, 0 if none can be read.
    public double voltage() {
        double volts = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : sensors) {
            double v = sensor.getVoltage();
            if (v > 0) {
                volts = Math.min(volts, v);
            }
        }
        return volts == Double.POSITIVE_INFINITY ? 0 : volts;
    }

    // Highest reading over the last SAG_WINDOW_SEC seconds (ignores short dips under load).
    public double restingVoltage() {
        double now = clock.seconds();
        if (lastReadSec < 0 || now - lastReadSec >= READ_INTERVAL_SEC) {
            lastReadSec = now;
            recent.addLast(new double[]{now, voltage()});
        }
        while (recent.size() > 1 && recent.peekFirst()[0] < now - SAG_WINDOW_SEC) {
            recent.removeFirst();
        }
        double best = 0;
        for (double[] r : recent) {
            best = Math.max(best, r[1]);
        }
        return best;
    }

    public boolean isLow() {
        double v = restingVoltage();
        return v > 0 && v < LOW_BATTERY_VOLTS;
    }

    // Adds the battery line, or a big warning when low. The first time it's low, the Driver
    // Station also says "Low battery" and the given gamepads rumble.
    public void report(Telemetry telemetry, Gamepad... gamepads) {
        double v = restingVoltage();
        if (v > 0 && v < LOW_BATTERY_VOLTS) {
            telemetry.addLine("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
            telemetry.addLine(String.format("!!!   LOW BATTERY: %.2f V  (under %.1f V)   !!!", v, LOW_BATTERY_VOLTS));
            telemetry.addLine("!!!   CHANGE THE BATTERY - SHOTS WILL FALL SHORT   !!!");
            telemetry.addLine("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
            if (!alerted) {
                alerted = true;
                try {
                    telemetry.speak("Low battery. Change the battery.");
                } catch (RuntimeException e) {
                    // Not every Telemetry (e.g. the dashboard's) supports speech.
                }
                for (Gamepad gamepad : gamepads) {
                    gamepad.rumble(1000);
                    gamepad.setLedColor(1, 0, 0, 5000);
                }
            }
        } else {
            telemetry.addData("Battery", v > 0 ? String.format("%.2f V", v) : "unknown");
        }
    }
}
