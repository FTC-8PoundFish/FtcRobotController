/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static org.firstinspires.ftc.config.TurretConfig.BlockerBase;
import static org.firstinspires.ftc.config.TurretConfig.BlockerOpen;
import static org.firstinspires.ftc.config.TurretConfig.MaxBlockerWaitTime;
import static org.firstinspires.ftc.config.TurretConfig.TurretBase;
import static org.firstinspires.ftc.config.TurretConfig.TurretGap;
import static org.firstinspires.ftc.config.TurretConfig.TurretVelocity;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "TurretTest", group = "OpMode")
public class TurretTest extends OpMode {
    // Manual turret speed: servo position change per second while dpad_up / dpad_down is held
    // (0.05 = 5% of the servo's travel per second). Lower it to turn even slower.
    private static final double TURRET_MANUAL_PER_SEC = 0.05;
    // Longest loop time counted toward one step, so a slow loop can't turn into a jump.
    private static final double TURRET_MAX_STEP_DT = 0.05;
    private DcMotorEx launcher = null;
    private DcMotor neoWindmill = null;
    private DcMotor intake = null;
    private Servo blocker = null;
    private Servo turret = null;
    boolean stopIntake = false;
    boolean thisIsSoWeDontGetAPenalty = false;
    private double turretPos = TurretBase;
    private double lastLoopTime = -1;
    private long rightBumperHeldSince = -1;
    private boolean intakeLatchedOn = false;
    private WindmillFeeder windmillFeeder;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        neoWindmill = hardwareMap.get(DcMotor.class, "NEO");
        turret = hardwareMap.get(Servo.class, "turret");
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(BlockerBase);
        // Send the starting position now, so the first dpad press moves slowly from here
        // instead of the servo snapping to turretPos at full speed.
        turret.setPosition(turretPos);
        intake.setZeroPowerBehavior(BRAKE);
        neoWindmill.setPower(0);
        neoWindmill.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillFeeder = new WindmillFeeder(neoWindmill);
        intake.setZeroPowerBehavior(BRAKE);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
    }

    @Override
    public void loop() {
        launch();
        if (gamepad1.right_trigger_pressed) {
            thisIsSoWeDontGetAPenalty = true;
            intake.setPower(-1);
            neoWindmill.setPower(-0.3);
            stopIntake = true;
        }
        if (stopIntake && !gamepad1.right_trigger_pressed) {
            intake.setPower(0);
            neoWindmill.setPower(0.4);
        }
        if (gamepad1.left_trigger_pressed) {
            thisIsSoWeDontGetAPenalty = true;
            stopIntake = false;
            intake.setPower(1);
            neoWindmill.setPower(0.4);
            intakeLatchedOn = true;
        }
        telemetry.addData("blockerPos", blocker.getPosition());
        telemetry.update();

        double now = getRuntime();
        double dt = lastLoopTime < 0 ? 0 : now - lastLoopTime;
        lastLoopTime = now;
        if (gamepad1.right_trigger_pressed) {
            intakeLatchedOn = false;
        }
        boolean turretUp = gamepad1.dpad_up;
        boolean turretDown = gamepad1.dpad_down;
        boolean blockerUp = gamepad1.dpad_left;
        boolean blockerDown = gamepad1.dpad_right;
        if (gamepad1.dpad_up || gamepad1.dpad_down) {
            thisIsSoWeDontGetAPenalty = true;
        }
        if (turretUp != turretDown) { // ignore both held at once
            // Move a little each loop: TURRET_MANUAL_PER_SEC times the loop time (capped).
            double step = TURRET_MANUAL_PER_SEC * Math.min(dt, TURRET_MAX_STEP_DT);
            if (turretUp) {
                setTurret(turretPos + step);
            } else if (turretDown) {
                setTurret(turretPos - step);
            }
        }
        //        if (gamepad1.left_bumper){
        //            setTurret(BlockerBase/2);
        //        }
        //        if (gamepad1.x){
        //            setTurret(BlockerBase);
        //        }
        if (blockerUp != blockerDown) { // ignore both held at once
            if (blockerUp) {
                //                setBlocker(BlockerBase + step);
                blocker.setPosition(BlockerOpen);
            } else if (blockerDown) {
                blocker.setPosition(BlockerBase);
            }
        }
        telemetry.addData("turretPos", turret.getPosition());
        telemetry.update();
    }

    void launch() {
        String speed =
                launcher.getVelocity()
                        + ":"
                        + TurretVelocity
                        + ": "
                        + (Math.abs(TurretVelocity) - Math.abs(TurretGap));
        telemetry.addData("Launcher Speed", speed);
        telemetry.update();
        if (gamepad1.right_bumper) {
            if (rightBumperHeldSince < 0) {
                rightBumperHeldSince = System.currentTimeMillis();
            }
            launcher.setVelocity(TurretVelocity);
        } else {
            rightBumperHeldSince = -1;
            launcher.setVelocity(0);
        }
        if (gamepad1.right_bumper) {
            launcher.setVelocity(TurretVelocity);
            if (Math.abs(launcher.getVelocity()) > (Math.abs(TurretVelocity) - Math.abs(TurretGap))
                    || rightBumperHeldSince - System.currentTimeMillis() > MaxBlockerWaitTime) {
                telemetry.addLine("Blocker Opening");
                blocker.setPosition(BlockerOpen);
                neoWindmill.setPower(1);
            }
        } else {
            if (!gamepad1.dpad_left) {
                blocker.setPosition(BlockerBase);
            }
            if (thisIsSoWeDontGetAPenalty) {
                neoWindmill.setPower(0.6);
            }
        }
    }

    private void setTurret(double pos) {
        turretPos = Math.max(0.0, Math.min(1.0, pos));
        turret.setPosition(turretPos);
    }
}
