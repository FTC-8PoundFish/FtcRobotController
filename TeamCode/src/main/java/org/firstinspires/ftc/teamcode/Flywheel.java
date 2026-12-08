package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.config.TurretConfig.BlockerBase;
import static org.firstinspires.ftc.config.TurretConfig.BlockerOpen;
import static org.firstinspires.ftc.config.TurretConfig.TurretGap;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.config.TurretConfig;

/*
 * The shooter as one unit: launcher flywheel (with its velocity PIDF), the blocker gate in
 * front of it, the windmill ("NEO") that feeds balls through the pollen path, and the intake.
 *
 *   Flywheel flywheel = new Flywheel(hardwareMap);   // in init()
 *   flywheel.spinUp(TurretVelocity);
 *   if (flywheel.atSpeed(TurretVelocity)) flywheel.feed();
 *   flywheel.stop();
 *
 * The constructor does the setup every OpMode used to copy: directions, launcher in
 * RUN_USING_ENCODER with TurretConfig.launcherPidf(), blocker closed, windmill stopped,
 * intake on BRAKE. The hardware is public for anything not covered here (e.g. the intake's
 * current alert in the anti-jam OpModes).
 *
 * Hardware names must match the robot configuration: "launcher", "blocker", "NEO", "intake".
 */
public class Flywheel {
    public final DcMotorEx launcher;
    public final Servo blocker;
    public final DcMotor windmill;
    public final DcMotorEx intake;

    public Flywheel(HardwareMap hardwareMap) {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        setPidf(TurretConfig.launcherPidf());

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(BlockerBase);

        windmill = hardwareMap.get(DcMotor.class, "NEO");
        windmill.setDirection(DcMotorSimple.Direction.REVERSE);
        windmill.setPower(0);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // ---- Launcher ----

    public void setPidf(PIDFCoefficients pidf) {
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    /** Run the launcher at this velocity (ticks/s) with the PIDF. */
    public void spinUp(double velocity) {
        launcher.setVelocity(velocity);
    }

    public void stopLauncher() {
        launcher.setVelocity(0);
    }

    public double getVelocity() {
        return launcher.getVelocity();
    }

    /** True when the launcher speed is within TurretGap of target. */
    public boolean atSpeed(double target) {
        return Math.abs(Math.abs(getVelocity()) - Math.abs(target)) <= Math.abs(TurretGap);
    }

    // ---- Blocker ----

    public void openBlocker() {
        blocker.setPosition(BlockerOpen);
    }

    public void closeBlocker() {
        blocker.setPosition(BlockerBase);
    }

    // ---- Feeding ----

    /** Open the blocker and run the windmill at full power, sending balls into the launcher. */
    public void feed() {
        openBlocker();
        windmill.setPower(1);
    }

    public void setWindmill(double power) {
        windmill.setPower(power);
    }

    public double getWindmill() {
        return windmill.getPower();
    }

    // ---- Intake ----

    public void setIntake(double power) {
        intake.setPower(power);
    }

    public double getIntake() {
        return intake.getPower();
    }

    /** Launcher, windmill and intake off, blocker closed. */
    public void stop() {
        stopLauncher();
        windmill.setPower(0);
        intake.setPower(0);
        closeBlocker();
    }
}
