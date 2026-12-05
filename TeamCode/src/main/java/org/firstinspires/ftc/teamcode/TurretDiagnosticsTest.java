package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.config.BericBericConfig.*;

@TeleOp(name = "Turret Diagnostics Test", group = "Diagnostics")
public class TurretDiagnosticsTest extends OpMode {

    private Servo turret;

    @Override
    public void init() {
        turret = hardwareMap.get(Servo.class, "turret");
        turret.setPosition(TURRET_CENTER);
        telemetry.addData(
                "Status", "Diagnostics Initialized. Use Dpad Up/Down to adjust position.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Manually step the servo position with Dpad for range checking
        if (gamepad1.dpad_up) {
            TURRET_CENTER += 0.001;
        } else if (gamepad1.dpad_down) {
            TURRET_CENTER -= 0.001;
        }

        // Clamp between 0.0 and 1.0
        TURRET_CENTER = Math.max(0.0, Math.min(1.0, TURRET_CENTER));
        turret.setPosition(TURRET_CENTER);

        // Telemetry readout
        telemetry.addData("Commanded Servo Position", TURRET_CENTER);
        telemetry.addData("Actual Turret Servo Position", turret.getPosition());
        telemetry.update();
    }
}
