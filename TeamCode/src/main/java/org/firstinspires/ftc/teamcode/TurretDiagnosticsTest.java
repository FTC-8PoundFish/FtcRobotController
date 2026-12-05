package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

//@TeleOp(name = "Turret Diagnostics Test", group = "Diagnostics")
public class TurretDiagnosticsTest extends OpMode {

    private Servo turret;
    private double testPosition = 0.774;

    @Override
    public void init() {
        turret = hardwareMap.get(Servo.class, "turret");
        turret.setPosition(testPosition);
        telemetry.addData(
                "Status", "Diagnostics Initialized. Use Dpad Up/Down to adjust position.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Manually step the servo position with Dpad for range checking
        if (gamepad1.dpad_up) {
            testPosition += 0.001;
        } else if (gamepad1.dpad_down) {
            testPosition -= 0.001;
        }

        // Clamp between 0.0 and 1.0
        testPosition = Math.max(0.0, Math.min(1.0, testPosition));
        turret.setPosition(testPosition);

        // Telemetry readout
        telemetry.addData("Commanded Servo Position", testPosition);
        telemetry.addData("Actual Turret Servo Position", turret.getPosition());
        telemetry.update();
    }
}
