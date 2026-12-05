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
import static org.firstinspires.ftc.config.FlowerConfig.flower90Deg;
import static org.firstinspires.ftc.config.FlowerConfig.flowerHome;
import static org.firstinspires.ftc.config.LauncherConfig.launcherGap;
import static org.firstinspires.ftc.config.TurretConfig.TurretVelocity;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Same as DriveTest ("Driving"), but with no Limelight at all: no camera setup and no
 * AprilTag checks. The R1 turret aim points the turret at the Hive using odometry only.
 *
 * Launcher speeds come from LauncherConfig (tunable on FTC Dashboard).
 */
// @TeleOp(name = "noLimelight", group = "OpMode")
public class noLimelight extends OpMode {

    private DcMotor frontRight, frontLeft, backRight, backLeft;
    private DcMotorEx launcher = null;
    private DcMotor neoWindmill = null;
    private DcMotor intake = null;
    private Servo blocker = null;
    // Flower positions come from FlowerConfig (tunable on FTC Dashboard).
    double flowerPos;
    protected final PoseFactory p = PoseFactory.degrees();
    // Where the turret aims. dpad_right toggles it between these two.
    private final Pose hiveA = p.of(82, 82, 0);
    private final Pose hiveB = p.of(82, 49, 0);
    private Pose Hive = hiveA;
    // For detecting a new dpad_right press (down this loop, up last loop).
    private boolean squareWasDown = false;
    // For detecting a new circle press (down this loop, up last loop).
    private boolean circleWasDown = false;

    // aimTurret(): points the turret servo at the Hive using odometry.
    // Calibrate these on the robot:
    //   TURRET_CENTER: servo position with the turret facing straight ahead.
    //   TURRET_POS_PER_DEG: servo position change per degree of turret rotation (worked out
    //     from the gear ratio below), with increasing position = turret turns counter-clockwise
    //     (left). Make TURRET_GEAR_RATIO negative if the turret turns the other way.
    private static final double TURRET_CENTER = 0.25;
    // The servo turns TURRET_GEAR_RATIO degrees for every 1 degree the turret turns, and its
    // full 0..1 travel is SERVO_RANGE_DEG degrees. So 1 degree of turret needs
    // TURRET_GEAR_RATIO / SERVO_RANGE_DEG of servo position, and the turret can reach
    // SERVO_RANGE_DEG / TURRET_GEAR_RATIO degrees in total (about +/-55 deg from center).
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double SERVO_RANGE_DEG = 1800.0;
    private static final double turretHome = 0.25;
    private static final double TURRET_POS_PER_DEG = TURRET_GEAR_RATIO / SERVO_RANGE_DEG;
    private static final long TURRET_TIMEOUT_MS = 3_000;
    // True from an R1 press until aimTurret() finishes (or it's cancelled). launch() doesn't
    // open the blocker while this is true.
    private boolean aimingTurret = false;
    private long turretAimStartedAt;
    // Last position sent to the turret servo.
    private double turretPos = TURRET_CENTER;
    // Manual turret: R1 raises turretPos, R2 lowers it, by this much per second held.
    private static final double TURRET_MANUAL_PER_SEC = 0.25;
    // getRuntime() of the previous loop, for the manual turret speed; -1 before the first loop.
    private double lastLoopTime = -1;
    private final RobotRocker rocker = new RobotRocker();
    private Servo leftflowerIntakeServo = null;
    private Servo turret = null;
    boolean stopIntake = false;
    private long timeNow;
    // When right_bumper started being held, or -1 when it isn't held.
    private long rightBumperHeldSince = -1;

    // Stick values smaller than this are treated as 0, so a stick that doesn't rest
    // exactly at center won't creep the robot.
    private static final double STICK_DEADBAND = 0.05;
    // True after left_trigger turns the intake on, until right_trigger is used.
    private boolean intakeLatchedOn = false;

    // Heading (radians) that faces Hive.
    private double hiveHeading;
    private Follower follower;

    @Override
    public void start() {}

    @Override
    public void init() {
        // Initialize the hardware variables. Note that the strings used here as parameters
        // to 'get' must correspond to the names assigned during the robot configuration
        // step (using the FTC Robot Controller app on the phone).
        frontRight = hardwareMap.get(DcMotor.class, "rightFront");
        frontLeft = hardwareMap.get(DcMotor.class, "leftFront");
        backRight = hardwareMap.get(DcMotor.class, "rightBack");
        backLeft = hardwareMap.get(DcMotor.class, "leftBack");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        neoWindmill = hardwareMap.get(DcMotor.class, "NEO");
        turret = hardwareMap.get(Servo.class, "turret");
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(0.165);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        turret.setPosition(turretHome);
        intake.setZeroPowerBehavior(BRAKE);
        leftflowerIntakeServo = hardwareMap.get(Servo.class, "flowey");
        leftflowerIntakeServo.setDirection(Servo.Direction.FORWARD);
        // Read flowerHome() here rather than at construction so a dashboard change applies
        // the next time this OpMode is initialized.
        flowerPos = flowerHome();

        leftflowerIntakeServo.setPosition(flowerPos);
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
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        Pose cornerPose = new Pose(0, 0, Math.toRadians(0));
        // On the fly Pose creation, we dont recommend this for Autonomous. Only accepts radians for
        // heading
        follower.setPose(cornerPose);
    }

    @Override
    public void loop() {
        double drive = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double turn = deadband(gamepad1.right_stick_x);
        follower.update();
        Pose robotPose = follower.pose(); // returns a Pose object
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
        double[] speeds = {
            (drive + strafe + turn),
            (drive - strafe - turn),
            (drive - strafe + turn),
            (drive + strafe - turn)
        };
        if (gamepad1.dpad_left) {
            Pose cornerPose = new Pose(133.5, 133.5, Math.toRadians(0));
            // On the fly Pose creation, we dont recommend this for Autonomous. Only accepts radians
            // for heading
            follower.setPose(cornerPose); // overrides our pose
        }
        follower.update();
        // Panic stop: while square is held, everything is stopped and the rest of loop()
        // is skipped, so nothing can start again until it's released.
        if (gamepad1.square) {
            panicStop();
            return;
        }

        // Holding y with both sticks centered rocks the robot forward and back (see
        // RobotRocker). Any stick input takes over, so normal driving always wins.
        boolean sticksCentered =
                drive == 0 && strafe == 0 && turn == 0 && deadband(gamepad1.right_stick_y) == 0;
        boolean rocking = gamepad1.y && sticksCentered;
        double rock = rocker.drive(rocking);
        if (rocking) {
            drive = rock;
        }
        launch();
        if (gamepad1.right_trigger_pressed) {
            intake.setPower(-1);
            neoWindmill.setPower(-1);
            stopIntake = true;
        }
        if (stopIntake && !gamepad1.right_trigger_pressed) {
            intake.setPower(0);
            neoWindmill.setPower(0.6);
        }
        if (gamepad1.left_trigger_pressed) {
            stopIntake = false;
            intake.setPower(1);
            neoWindmill.setPower(0.6);
            intakeLatchedOn = true;
        }
        if (gamepad1.right_trigger_pressed) {
            intakeLatchedOn = false;
        }
        // dpad_down = home + 90 degrees, dpad_up = home (mirrored on each side).
        if (gamepad1.dpad_down || gamepad1.dpad_up) {
            if (gamepad1.dpad_down) {
                flowerPos = flowerHome() + flower90Deg();
            } else if (gamepad1.dpad_up) {
                flowerPos = flowerHome();
            }
            flowerPos = Math.max(0.0, Math.min(1.0, flowerPos));
            leftflowerIntakeServo.setPosition(flowerPos);
        }

        // Loop through all values in the speeds[] array and find the greatest
        // *magnitude*.  Not the greatest velocity.
        double max = Math.abs(speeds[0]);
        for (double speed : speeds) {
            if (max < Math.abs(speed)) max = Math.abs(speed);
        }

        // If and only if the maximum is outside the range we want it to be,
        // normalize all the other speeds based on the given speed value.
        if (max > 1) {
            for (int i = 0; i < speeds.length; i++) speeds[i] /= max;
        }

        // Each press of dpad_right switches the Hive between hiveA and hiveB.
        boolean hiveChange = gamepad1.dpad_right && !squareWasDown;
        squareWasDown = gamepad1.dpad_right;
        if (hiveChange) {
            Hive = (Hive == hiveA) ? hiveB : hiveA;
        }
        telemetry.addData("Hive", "(%.0f, %.0f) - dpad_right to switch", Hive.x(), Hive.y());
        boolean turretTurn = gamepad1.circle && !circleWasDown;
        circleWasDown = gamepad1.circle;
        if (turretTurn) {
            aimTurret();
        }
        // The turret aim (aimTurret()) is started by pressing R1 together with the launcher; see
        // launch(). It finishes on its own, and the robot can keep driving meanwhile.
        if (aimingTurret && System.currentTimeMillis() - turretAimStartedAt > TURRET_TIMEOUT_MS) {
            aimingTurret = false;
            telemetry.addData("Turret", "timed out");
        }
        // Manual turret: hold R1 to raise turretPos, R2 to lower it.
        double now = getRuntime();
        double dt = lastLoopTime < 0 ? 0 : now - lastLoopTime;
        lastLoopTime = now;
        // While R1 is held, re-aim every loop so the turret keeps facing the Hive as the
        // robot's heading (and position) changes. The first aim also clears aimingTurret, which
        // lets launch() open the blocker.
        if (gamepad1.right_bumper) {
            aimTurret();
        }
        telemetry.addData(
                "Turret pos", "%.3f (center %.3f) - R1 up / R2 down", turretPos, TURRET_CENTER);
        telemetry.addData("PosNow", turret.getPosition());

        // apply the calculated values to the motors.
        frontLeft.setPower(speeds[0]);
        frontRight.setPower(speeds[1]);
        backLeft.setPower(speeds[2]);
        backRight.setPower(speeds[3]);
    }

    private static double deadband(double value) {
        return Math.abs(value) < STICK_DEADBAND ? 0 : value;
    }

    // Stop every motor and servo that moves: drivetrain (and any follower path or hold),
    // launcher, intake and windmill. The intake stays off after release until a trigger
    // turns it back on.
    private void panicStop() {
        follower.stop();
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        launcher.setVelocity(0);
        intake.setPower(0);
        intakeLatchedOn = false;
        stopIntake = false;
        rightBumperHeldSince = -1;
        // Cancel any turret aim, so it doesn't pick up again after release.
        // The turret servo just stays where it is.
        aimingTurret = false;
        telemetry.addData("PANIC STOP", "release square to drive again");
        telemetry.update();
    }

    // Point the turret at Hive using odometry only (no camera): the angle from the robot to
    // Hive, minus the robot's heading. Sets the servo once and finishes, so launch() can open
    // the blocker right away.
    //   toHive  = field angle from the robot to the Hive (from x/y)
    //   heading = the robot's field heading (from odometry)
    //   rel     = toHive - heading, wrapped to -180..180 = where the Hive is relative to the
    //             robot's front, which is the angle the turret has to turn from center.
    private void aimTurret() {
        Pose current = follower.pose();
        double toHive = Math.atan2(Hive.y() - current.y(), Hive.x() - current.x());
        double heading = current.heading();
        double rel = toHive - heading;
        double relDeg = Math.toDegrees(Math.atan2(Math.sin(rel), Math.cos(rel)));
        setTurret(TURRET_CENTER + relDeg * TURRET_POS_PER_DEG);
        telemetry.addData(
                "Turret aim",
                "to Hive %.1f, heading %.1f, turret %.1f deg, pos %.3f",
                Math.toDegrees(toHive),
                Math.toDegrees(heading),
                relDeg,
                turretPos);
        aimingTurret = false; // done
    }

    // Send a position to the turret, kept inside the servo's 0..1 range.
    private void setTurret(double pos) {
        turretPos = Math.max(0.0, Math.min(1.0, pos));
        turret.setPosition(turretPos);
    }

    void launch() {
        /*
         * Calling gamepad1.right_bumper returns a boolean which will be true if the bumper is
         * held down, and false if it is not. Notably, this will continue to be true for every
         * cycle of our code that the driver holds down that bumper.
         * The first step of our launch() function is checking to see if the user is currently
         * holding down the right gamepad. If they are, then we want to start spinning up the launcher.
         * Otherwise, we start spinning the launcher down.
         */
        if (gamepad1.right_bumper) {
            if (rightBumperHeldSince < 0) {
                rightBumperHeldSince = System.currentTimeMillis();
                // R1 just pressed: aim the turret at the Hive while the launcher spins up.
                aimingTurret = true;
                turretAimStartedAt = System.currentTimeMillis();
            }
            launcher.setVelocity(TurretVelocity);
        } else {
            if (rightBumperHeldSince >= 0) {
                // R1 just released: stop aiming and send the turret home once. (Doing this
                // every loop would undo a circle aim straight away.)
                aimingTurret = false;
                setTurret(turretHome);
            }
            rightBumperHeldSince = -1;
            launcher.setVelocity(500);
        }
        if (gamepad1.right_bumper) {
            if (aimingTurret) {
            } else {
                if (launcher.getVelocity() > TurretVelocity - launcherGap) {
                    blocker.setPosition(0.4);
                }
            }
        } else {
            blocker.setPosition(0);
        }
    }
}
