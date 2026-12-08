package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.config.FlywheelTunerConfig.D;
import static org.firstinspires.ftc.config.FlywheelTunerConfig.F;
import static org.firstinspires.ftc.config.FlywheelTunerConfig.FEED_POWER;
import static org.firstinspires.ftc.config.FlywheelTunerConfig.GAP;
import static org.firstinspires.ftc.config.FlywheelTunerConfig.GATE_FEED;
import static org.firstinspires.ftc.config.FlywheelTunerConfig.I;
import static org.firstinspires.ftc.config.FlywheelTunerConfig.P;
import static org.firstinspires.ftc.config.FlywheelTunerConfig.TARGET_VELOCITY;
import static org.firstinspires.ftc.config.TurretConfig.BlockerBase;
import static org.firstinspires.ftc.config.TurretConfig.BlockerOpen;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * Launcher (flywheel) PIDF tuner. Graph "target", "velocity" and "error" on FTC Dashboard
 * while changing FlywheelTunerConfig live.
 *
 * Controls (gamepad1):
 *   A             toggle the launcher on/off at TARGET_VELOCITY (velocity PIDF)
 *   B (hold)      full power, no PID: measures max velocity and suggests F = 32767 / max
 *   right bumper  (hold) open the blocker and feed with the windmill (pollen path) and the
 *                 intake together, e.g. to fire 4 balls (the 4th sits outside the pollen path
 *                 and only the intake can push it); with GATE_FEED, both pause whenever the
 *                 speed is out of GAP
 *   right trigger press to toggle the blocker open/closed (load balls through the gate)
 *   X             reset the burst stats
 *
 * Burst stats: each time the speed falls below TARGET - GAP while feeding counts as a shot.
 * For each one it records how far the speed dropped and how long it took to get back within
 * GAP ("recovery"), which is what the tuning should make small.
 */
@TeleOp(name = "FlywheelTuner", group = "OpMode")
public class FlywheelTuner extends OpMode {
    private DcMotorEx launcher;
    private DcMotor neoWindmill;
    private DcMotor intake;
    private Servo blocker;

    private boolean launcherOn = false;
    private boolean aWasDown = false;
    private boolean measuring = false;
    private boolean blockerToggledOpen = false;  // right trigger toggle
    private boolean rtWasDown = false;

    // Last PIDF sent to the hub, so it's only rewritten when the dashboard changes it.
    private double sentP = Double.NaN, sentI = Double.NaN, sentD = Double.NaN, sentF = Double.NaN;

    private double maxMeasured = 0;

    // Burst stats.
    private int shots = 0;
    private boolean dropped = false;      // currently below TARGET - GAP
    private double dropStart = 0;         // runtime when the current drop began
    private double dropMin = 0;           // lowest velocity in the current drop
    private double lastDrop = 0, lastRecoveryMs = 0;
    private double worstDrop = 0, worstRecoveryMs = 0;

    @Override
    public void init() {
        // Same hardware setup as TrueDrive / the autos.
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        neoWindmill = hardwareMap.get(DcMotor.class, "NEO");
        neoWindmill.setDirection(DcMotorSimple.Direction.REVERSE);
        neoWindmill.setPower(0);
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0);
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(BlockerBase);

        // Send telemetry to both the Driver Station and the dashboard (for graphs).
        // Send to the dashboard every 25 ms (default 100 ms) so each ball's dip shows separately.
        FtcDashboard.getInstance().setTelemetryTransmissionInterval(25);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("A = launcher on/off, hold B = measure max, hold RB = feed, RT = blocker toggle, X = reset stats");
        telemetry.update();
    }

    @Override
    public void loop() {
        double now = getRuntime();

        if (gamepad1.a && !aWasDown) {
            launcherOn = !launcherOn;
        }
        aWasDown = gamepad1.a;
        if (gamepad1.x) {
            resetStats();
        }

        double velocity = Math.abs(launcher.getVelocity());

        if (gamepad1.b) {
            // Full power with no PID, to find the real top speed for F.
            if (!measuring) {
                measuring = true;
                maxMeasured = 0;
                launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            launcher.setPower(1);
            maxMeasured = Math.max(maxMeasured, velocity);
        } else {
            if (measuring) {
                measuring = false;
                launcher.setPower(0);
                launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                sentF = Double.NaN;  // mode change: resend PIDF below
            }
            applyPidfIfChanged();
            launcher.setVelocity(launcherOn ? TARGET_VELOCITY : 0);
        }

        // Feeding.
        boolean inBand = Math.abs(velocity - TARGET_VELOCITY) <= GAP;
        boolean feeding = gamepad1.right_bumper;
        // Right trigger toggles the blocker open/closed (e.g. to load balls into the pollen
        // path by hand). Feeding always opens it; when feeding stops it goes back to the toggle.
        if (gamepad1.right_trigger_pressed && !rtWasDown) {
            blockerToggledOpen = !blockerToggledOpen;
        }
        rtWasDown = gamepad1.right_trigger_pressed;
        if (feeding) {
            blocker.setPosition(BlockerOpen);
            // Pollen path (windmill) and intake together: the 4th ball sits outside the pollen
            // path tube, so only the intake can push it in.
            double feedPower = !GATE_FEED || inBand ? FEED_POWER : 0;
            neoWindmill.setPower(feedPower);
            intake.setPower(feedPower);
        } else {
            blocker.setPosition(blockerToggledOpen ? BlockerOpen : BlockerBase);
            neoWindmill.setPower(0);
            intake.setPower(0);
        }

        // Burst stats: a drop below the band while the launcher runs counts as a shot.
        if (launcherOn && !measuring) {
            if (!dropped && velocity < TARGET_VELOCITY - GAP && feeding) {
                dropped = true;
                dropStart = now;
                dropMin = velocity;
            } else if (dropped) {
                dropMin = Math.min(dropMin, velocity);
                if (inBand) {
                    dropped = false;
                    shots++;
                    lastDrop = TARGET_VELOCITY - dropMin;
                    lastRecoveryMs = (now - dropStart) * 1000;
                    worstDrop = Math.max(worstDrop, lastDrop);
                    worstRecoveryMs = Math.max(worstRecoveryMs, lastRecoveryMs);
                }
            }
        }

        // Numbers for the dashboard graph.
        telemetry.addData("target", launcherOn && !measuring ? TARGET_VELOCITY : 0);
        telemetry.addData("velocity", velocity);
        telemetry.addData("error", (launcherOn ? TARGET_VELOCITY : 0) - velocity);
        telemetry.addData("current (A)", launcher.getCurrent(CurrentUnit.AMPS));

        telemetry.addData("Mode", measuring ? "MEASURING full power" : launcherOn ? "ON" : "off");
        telemetry.addData("PIDF", "P %.2f  I %.2f  D %.2f  F %.2f", P, I, D, F);
        if (maxMeasured > 0) {
            telemetry.addData("Max velocity", "%.0f  -> suggested F = %.2f, P start ~ %.2f",
                    maxMeasured, 32767 / maxMeasured, 0.1 * 32767 / maxMeasured);
        }
        telemetry.addData("Blocker", feeding || blockerToggledOpen ? "OPEN" : "closed");
        telemetry.addData("Feeding", feeding ? (GATE_FEED && !inBand ? "paused (out of band)" : "yes") : "no");
        telemetry.addData("Shots", "%d  last: drop %.0f, recovery %.0fms  worst: drop %.0f, recovery %.0fms",
                shots, lastDrop, lastRecoveryMs, worstDrop, worstRecoveryMs);
        telemetry.update();
    }

    // Only write PIDF to the hub when a value changed (each write is a hub command).
    private void applyPidfIfChanged() {
        if (P != sentP || I != sentI || D != sentD || F != sentF) {
            launcher.setVelocityPIDFCoefficients(P, I, D, F);
            sentP = P;
            sentI = I;
            sentD = D;
            sentF = F;
        }
    }

    private void resetStats() {
        shots = 0;
        dropped = false;
        lastDrop = lastRecoveryMs = worstDrop = worstRecoveryMs = 0;
    }

    @Override
    public void stop() {
        launcher.setPower(0);
        neoWindmill.setPower(0);
        intake.setPower(0);
        blocker.setPosition(BlockerBase);
    }
}
