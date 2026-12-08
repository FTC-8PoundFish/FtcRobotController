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
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;
import static org.firstinspires.ftc.config.AntiJamConfig.INTAKE_JAM_AMPS;
import static org.firstinspires.ftc.config.AntiJamConfig.INTAKE_SPINUP_MS;
import static org.firstinspires.ftc.config.AntiJamConfig.INTAKE_UNJAM_REVERSE_MS;
import static org.firstinspires.ftc.config.FlowerConfig.flower90Deg;
import static org.firstinspires.ftc.config.FlowerConfig.flowerHome;
import static org.firstinspires.ftc.config.FlowerConfig.flowerNectarBlock;
import static org.firstinspires.ftc.config.TurretConfig.BlockerBase;
import static org.firstinspires.ftc.config.TurretConfig.BlockerOpen;
import static org.firstinspires.ftc.config.TurretConfig.DriveVelocity;
import static org.firstinspires.ftc.config.TurretConfig.MaxBlockerWaitTime;
import static org.firstinspires.ftc.config.TurretConfig.TURRET_BASE;
import static org.firstinspires.ftc.config.TurretConfig.TURRET_MAX;
import static org.firstinspires.ftc.config.TurretConfig.TURRET_MIN;
import static org.firstinspires.ftc.config.TurretConfig.TurretGap;
import static org.firstinspires.ftc.config.TurretConfig.windmillSpeed;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;


/*
 * Same as DriveTest ("Driving"), but with no Limelight at all: no camera setup and no
 * AprilTag checks. The R1 turret aim points the turret at the Hive using odometry only.
 *
 * Launcher speeds come from TurretConfig (tunable on FTC Dashboard).
 */
@TeleOp(name = "TRUE_DRIVE_ANTIJAM", group = "OpMode")
public class TrueDriveAntiJam extends OpMode {

    private DcMotor frontRight, frontLeft, backRight, backLeft;
    private DcMotorEx launcher = null;
    private DcMotor neoWindmill = null;
    private long rightBumperHeldSince = -1;
    // Windmill power just before R1 was pressed, restored on release (see launch()).
    private double windmillBeforeShot = 0;
    private static final double TURRET_MANUAL_PER_SEC = 0.09;
    // Longest loop time counted toward one step, so a slow loop can't turn into a jump.
    private static final double TURRET_MAX_STEP_DT = 0.05;
    // Manual turret limits (servo position), same range as the old click steps used.
    private DcMotorEx intake = null;
    private Servo blocker = null;
    // Flower positions come from FlowerConfig (tunable on FTC Dashboard).
    double flowerPos;
    boolean noHolding = true;
    // Last flower button action and when it happened, for telemetry.
    private String lastFlowerAction = "none";
    private double lastFlowerActionTime = -1;
    private boolean flowerAWasDown = false;   // a held last loop (to log once per press)
    // Turret position in 45-degree steps from TURRET_BASE: -2 = TURRET_MIN (-90 deg),
    // 0 = TURRET_BASE, +2 = TURRET_MAX (+90 deg).
    private int turretStep = 0;
    // Holding dpad_up/down this long (seconds) switches from a click to a slow move.
    private static final double FLOWER_LONG_PRESS_SEC = 0.4;
    // Slow flower speed while long-pressed: servo position change per second.
    private static final double FLOWER_MANUAL_PER_SEC = 0.1;
    private double flowerPressedSince = -1;   // runtime when the press started, -1 = not pressed
    private boolean flowerPressedDown = false; // true = dpad_down press, false = dpad_up
    private double loopDt = 0;

    double turretPos = TURRET_BASE;

    private final RobotRocker rocker = new RobotRocker();
    private Servo flowerIntakeServo = null;
    private Servo turret = null;
    boolean stopIntake = false;

    // Intake anti-jam (see handleIntake()).
    // INTAKE_JAM_AMPS, INTAKE_SPINUP_MS, INTAKE_UNJAM_REVERSE_MS come from AntiJamConfig.
    private enum IntakeState { OFF, FORWARD, UNJAM_REVERSE }
    private IntakeState intakeState = IntakeState.OFF;
    private long intakeStateSinceMs = 0;
    private int intakeJamCount = 0;
    private static final double STICK_DEADBAND = 0.05;
    private double lastLoopTime = -1;


    private Follower follower;


    @Override
    public void start(){
    }


    @Override
    public void init() {
        // Initialize the hardware variables. Note that the strings used here as parameters
        // to 'get' must correspond to the names assigned during the robot configuration
        // step (using the FTC Robot Controller app on the phone).
        frontRight = hardwareMap.get(DcMotor.class, "rightFront");
        frontLeft = hardwareMap.get(DcMotor.class, "leftFront");
        backRight = hardwareMap.get(DcMotor.class, "rightBack");
        backLeft = hardwareMap.get(DcMotor.class, "leftBack");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // isOverCurrent() turns true above this current; used by the anti-jam.
        intake.setCurrentAlert(INTAKE_JAM_AMPS, CurrentUnit.AMPS);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        neoWindmill = hardwareMap.get(DcMotor.class, "NEO");
        turret = hardwareMap.get(Servo.class, "turret");
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(BlockerBase);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        turret.setPosition(TURRET_BASE);
        intake.setZeroPowerBehavior(BRAKE);
        flowerIntakeServo = hardwareMap.get(Servo.class, "flowey");
        flowerIntakeServo.setDirection(Servo.Direction.FORWARD);
        // Read flowerHome() here rather than at construction so a dashboard change applies
        // the next time this OpMode is initialized.
        flowerPos = flowerHome();

        flowerIntakeServo.setPosition(flowerPos);
        // Debug: confirm the flower servo was found and got its starting position.
        telemetry.addData("Flower init", "home %.3f, +90 %.3f, getPosition %.3f, port %d, %s",
                flowerHome(), flower90Deg(), flowerIntakeServo.getPosition(),
                flowerIntakeServo.getPortNumber(), flowerIntakeServo.getConnectionInfo());
        follower = Constants.create(hardwareMap);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        neoWindmill.setPower(0);
        neoWindmill.setDirection(DcMotorSimple.Direction.REVERSE);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        frontRight.setZeroPowerBehavior(FLOAT);
        frontLeft.setZeroPowerBehavior(FLOAT);
        backLeft.setZeroPowerBehavior(FLOAT);
        backRight.setZeroPowerBehavior(FLOAT);
        intake.setZeroPowerBehavior(BRAKE);


        // The Pinpoint ("odo") is set up by the follower's localizer in Constants.create(),
        // with the tuned pod offsets. Don't reconfigure it here: setting the offsets to 0
        // made turning in place read as x/y movement.

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        Pose cornerPose = new Pose(0, 0, Math.toRadians(0));
        // On the fly Pose creation, we dont recommend this for Autonomous. Only accepts radians for heading
        follower.setPose(cornerPose);

    }

    @Override
    public void loop() {
        // Time since the last loop, used by the slow manual turret and flower moves.
        double now = getRuntime();
        loopDt = lastLoopTime < 0 ? 0 : now - lastLoopTime;
        lastLoopTime = now;

        updatePose();
//        handleTurret();
        handleDrive();
        launch();
        handleIntake();
        handleFlower();
        telemetry.update();
    }

    private static double deadband(double value) {
        return Math.abs(value) < STICK_DEADBAND ? 0 : value;
    }

    // Odometry: update the follower, show the pose, and let A reset the pose to the corner.
    private void updatePose() {
        follower.update();
        Pose robotPose = follower.pose();
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Follower Mode", follower.mode());
    }

    // Manual turret: each press of dpad_left / dpad_right turns the turret about 45 degrees.
    // TURRET_MIN..TURRET_BASE is 90 degrees and TURRET_BASE..TURRET_MAX is 90 degrees, so there
    // are 5 positions: MIN, halfway to BASE, BASE, halfway to MAX, MAX.
    private void handleTurret() {
        // prevent accidental press together with flower servo
        if (gamepad1.dpad_up || gamepad1.dpad_down) {
            return;
        }
        boolean turretUp = gamepad1.dpad_left;
        boolean turretDown = gamepad1.dpad_right;
        // One step per press: act only when a button goes down, and not while both are held.
        if (noHolding && turretUp != turretDown) {
            noHolding = false;
            if (turretUp) {
                turretStep = Math.min(2, turretStep + 1);
            } else {
                turretStep = Math.max(-2, turretStep - 1);
            }
            setTurret(turretStepPosition(turretStep));
        }
        if (!turretUp && !turretDown) {
            noHolding = true;
        }
        telemetry.addData("Turret", "step %d (%d deg), pos %.3f",
                turretStep, turretStep * 45, turret.getPosition());
    }

    // Servo position for a 45-degree step (-2..2). Each side of TURRET_BASE is split in half,
    // since MIN..BASE and BASE..MAX may cover different servo ranges.
    private static double turretStepPosition(int step) {
        if (step < 0) {
            return TURRET_BASE + (TURRET_BASE - TURRET_MIN) * step / 2.0;
        }
        return TURRET_BASE + (TURRET_MAX - TURRET_BASE) * step / 2.0;
    }

    // Mecanum drive from the sticks, plus rocking (Y with sticks centered).
    private void handleDrive() {
        double drive = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double turn = deadband(gamepad1.right_stick_x);

        // Holding y with both sticks centered rocks the robot forward and back (see
        // RobotRocker). Any stick input takes over, so normal driving always wins.
        boolean sticksCentered = drive == 0 && strafe == 0 && turn == 0
                && deadband(gamepad1.right_stick_y) == 0;
        boolean rocking = gamepad1.y && sticksCentered;
        double rock = rocker.drive(rocking);
        if (rocking) {
            drive = rock;
        }

        double[] speeds = {
                (drive + strafe + turn),
                (drive - strafe - turn),
                (drive - strafe + turn),
                (drive + strafe - turn)
        };

        // If any wheel is over 1, scale them all down by the largest magnitude.
        double max = 0;
        for (double speed : speeds) {
            max = Math.max(max, Math.abs(speed));
        }
        if (max > 1) {
            for (int i = 0; i < speeds.length; i++) speeds[i] /= max;
        }

        frontLeft.setPower(speeds[0]);
        frontRight.setPower(speeds[1]);
        backLeft.setPower(speeds[2]);
        backRight.setPower(speeds[3]);
    }

    // Intake: right trigger = reverse (spit out), left trigger = intake on (stays on).
    // Releasing the right trigger stops the intake until the left trigger turns it back on.
    //
    // Anti-jam while the intake runs forward: after INTAKE_SPINUP_MS (the start-up current
    // spike), if the motor goes over INTAKE_JAM_AMPS, reverse it for INTAKE_UNJAM_REVERSE_MS,
    // then go forward again (with a fresh spin-up period). This repeats until the jam clears,
    // or until the right trigger takes over.
    private void handleIntake() {
        long nowMs = System.currentTimeMillis();
        if (gamepad1.right_trigger_pressed) {
            intakeState = IntakeState.OFF;  // driver took over: no anti-jam
            intake.setPower(-1);
            setWindmillUnlessShooting(-1);
            stopIntake = true;
        }
        if (stopIntake && !gamepad1.right_trigger_pressed) {
            intake.setPower(0);
            setWindmillUnlessShooting(0);
        }
        if (gamepad1.left_trigger_pressed) {
            stopIntake = false;
            setWindmillUnlessShooting(windmillSpeed);
            if (intakeState == IntakeState.OFF) {
                // Just turned on: start forward with a spin-up period. While it's already
                // on (or un-jamming), holding the trigger doesn't restart anything.
                intakeState = IntakeState.FORWARD;
                intakeStateSinceMs = nowMs;
            }
        }

        boolean overCurrent = intake.isOverCurrent();
        switch (intakeState) {
            case FORWARD:
                intake.setPower(1);
                if (nowMs - intakeStateSinceMs >= INTAKE_SPINUP_MS && overCurrent) {
                    // Jammed: back off briefly.
                    intakeState = IntakeState.UNJAM_REVERSE;
                    intakeStateSinceMs = nowMs;
                    intakeJamCount++;
                    intake.setPower(-1);
                }
                break;
            case UNJAM_REVERSE:
                intake.setPower(-1);
                if (nowMs - intakeStateSinceMs >= INTAKE_UNJAM_REVERSE_MS) {
                    // Try forward again; the spin-up period ignores the restart spike.
                    intakeState = IntakeState.FORWARD;
                    intakeStateSinceMs = nowMs;
                    intake.setPower(1);
                }
                break;
            case OFF:
            default:
                break;  // right trigger / stop logic above owns the power
        }

        telemetry.addData("Intake", "%s, %.2f A (alert %.1f A, over %b), jams cleared %d",
                intakeState, intake.getCurrent(CurrentUnit.AMPS), INTAKE_JAM_AMPS,
                overCurrent, intakeJamCount);
    }

    // Shooting takes priority: while R1 is held, launch() owns the windmill, so the
    // intake controls leave it alone (they still drive the intake motor).
    private void setWindmillUnlessShooting(double power) {
        if (!gamepad1.right_bumper) {
            neoWindmill.setPower(power);
        }
    }

    // Flower: dpad_down = home + 90 degrees, dpad_up = home, a = home + nectar block.
    //   a (takes priority over the dpad): go to flowerHome() + flowerNectarBlock() and stay
    //   there after release, until a dpad press moves the flower again.
    //   Short click (released before FLOWER_LONG_PRESS_SEC): jump to the position on release.
    //   Long press: after FLOWER_LONG_PRESS_SEC, move slowly while held (dpad_down toward
    //   home + 90, dpad_up toward home) and stop where it is when released.
    private void handleFlower() {
        boolean down = gamepad1.dpad_down;
        boolean up = gamepad1.dpad_up;
        double now = getRuntime();
        if (gamepad1.a) {
            double nectar = flowerHome() + flowerNectarBlock();
            setFlower(nectar);
            if (!flowerAWasDown) {
                // Log once per press, not every loop.
                lastFlowerAction = String.format("a: nectar block, home %.3f + %.3f = %.3f",
                        flowerHome(), flowerNectarBlock(), nectar);
                lastFlowerActionTime = now;
            }
            flowerAWasDown = true;
            // Forget any dpad press in progress, so releasing it after a doesn't jump the flower.
            flowerPressedSince = -1;
        } else {
            flowerAWasDown = false;
            boolean pressed = down != up;  // ignore both held at once

            if (pressed) {
                if (flowerPressedSince < 0) {
                    flowerPressedSince = now;
                    flowerPressedDown = down;
                }
                if (now - flowerPressedSince >= FLOWER_LONG_PRESS_SEC) {
                    // Long press: slow move. dpad_down goes the direction of flower90Deg().
                    double dir = Math.signum(flower90Deg());
                    if (dir == 0) dir = 1;
                    double step = FLOWER_MANUAL_PER_SEC * Math.min(loopDt, TURRET_MAX_STEP_DT);
                    setFlower(flowerPos + (flowerPressedDown ? dir : -dir) * step);
                    lastFlowerAction = flowerPressedDown ? "dpad_down held: moving" : "dpad_up held: moving";
                    lastFlowerActionTime = now;
                }
            } else if (flowerPressedSince >= 0) {
                // Button released.
                if (now - flowerPressedSince < FLOWER_LONG_PRESS_SEC) {
                    // Short click: old behavior.
                    if (flowerPressedDown) {
                        setFlower(flowerHome() + flower90Deg());
                        lastFlowerAction = "dpad_down click: home + 90: " + (flowerHome() + flower90Deg());
                    } else {
                        setFlower(flowerHome());
                        lastFlowerAction = "dpad_up click: home: " + flowerHome();
                    }
                } else {
                    lastFlowerAction = "long press released: stopped";
                }
                lastFlowerActionTime = now;
                flowerPressedSince = -1;
            }
        }

        // Shown every loop (y or dpad) so the last action stays on screen after release.
        telemetry.addData("Flower", "%s, pos %.3f (%.1fs ago)", lastFlowerAction, flowerPos,
                lastFlowerActionTime < 0 ? 0 : now - lastFlowerActionTime);
        // Debug: what the servo was last told, and whether the button presses are seen.
        telemetry.addData("Flower debug", "getPosition %.3f, a %b, dpad_up %b, dpad_down %b, held %.2fs",
                flowerIntakeServo.getPosition(), gamepad1.a, up, down,
                flowerPressedSince < 0 ? 0 : now - flowerPressedSince);
    }

    // Launcher and blocker: R1 spins up the launcher and opens the blocker once ready;
    // releasing R1 stops the launcher and closes the blocker.
    void launch() {
        String speed = launcher.getVelocity() + ":" + DriveVelocity + ": " + (DriveVelocity - TurretGap);
        telemetry.addData("Launcher Speed", speed);
        if (gamepad1.right_bumper) {
            launcher.setVelocity(DriveVelocity);
            if (rightBumperHeldSince < 0) {
                rightBumperHeldSince = System.currentTimeMillis();
                // Remember the windmill power so it can be restored when R1 is released.
                windmillBeforeShot = neoWindmill.getPower();
            }
            // Open the blocker when ANY of these is true:
            //   1. launcher speed is within TurretGap of Driver
            //   2. R1 has been held for at least MaxBlockerWaitTime ms
            //   3. X is pressed (manual override)
            boolean atSpeed = Math.abs(Math.abs(launcher.getVelocity()) - Math.abs(DriveVelocity))
                    <= Math.abs(TurretGap);
            boolean waitedLongEnough = System.currentTimeMillis() - rightBumperHeldSince
                    >= MaxBlockerWaitTime;
            if (atSpeed || waitedLongEnough || gamepad1.x) {
                telemetry.addLine("Blocker Opening");
                blocker.setPosition(BlockerOpen);
                neoWindmill.setPower(1);
            }
        } else {
            if (rightBumperHeldSince >= 0) {
                // R1 just released: windmill back to windmillSpeed if the intake is running,
                // otherwise back to whatever it was before R1 was pressed. Done once, so
                // the intake controls are free to change it afterwards.
                if (intake.getPower() != 0) {
                    neoWindmill.setPower(windmillSpeed);
                } else {
                    neoWindmill.setPower(windmillBeforeShot);
                }
            }
            rightBumperHeldSince = -1;
            launcher.setVelocity(0);
            blocker.setPosition(BlockerBase);
        }
    }

    private void setFlower(double pos) {
        flowerPos = Math.max(0.0, Math.min(1.0, pos));
        flowerIntakeServo.setPosition(flowerPos);
    }

    private void setTurret(double pos) {
        turretPos = Math.max(0.0, Math.min(1.0, pos));
        turret.setPosition(turretPos);
    }
}
