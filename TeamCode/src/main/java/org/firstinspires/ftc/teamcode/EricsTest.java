
package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;
import static org.firstinspires.ftc.config.FlowerConfig.flower90Deg;
import static org.firstinspires.ftc.config.FlowerConfig.flowerHome;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;


//@TeleOp(name = "Berics TungTungTurretTest", group = "OpMode")
public class EricsTest extends OpMode {

    // ==========================================
    // HARDWARE
    // ==========================================

    private DcMotor frontRight, frontLeft, backRight, backLeft;

    private DcMotorEx launcher;
    private DcMotor neoWindmill;
    private DcMotor intake;

    private Servo blocker;
    private Servo turret;
    private Servo leftflowerIntakeServo;

    private Follower follower;


    // ==========================================
    // ROBOT CONFIGURATION
    // ==========================================

    private static final double STICK_DEADBAND = 0.05;

    // Turret gearing: 2.75 servo rotations per turret rotation
    private static final double TICKS_PER_REV = 0.55;

    private static final double TURRET_CENTER = 0.5;

    // Hive locations
    protected final PoseFactory p = PoseFactory.degrees();

    private final Pose hiveA = p.of(82, 82, 0);
    private final Pose hiveB = p.of(82, 49, 0);

    private Pose Hive = hiveA;


    // ==========================================
    // STATE VARIABLES
    // ==========================================

    private double flowerPos;

    private boolean hiveWasPressed = false;

    private boolean intakeLatchedOn = false;
    private boolean stopIntake = false;


    // ==========================================
    // INIT
    // ==========================================

    @Override
    public void init() {

        // Drivetrain
        frontRight = hardwareMap.get(DcMotor.class, "rightFront");
        frontLeft = hardwareMap.get(DcMotor.class, "leftFront");
        backRight = hardwareMap.get(DcMotor.class, "rightBack");
        backLeft = hardwareMap.get(DcMotor.class, "leftBack");

        // Other motors
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        neoWindmill = hardwareMap.get(DcMotor.class, "NEO");

        // Servos
        turret = hardwareMap.get(Servo.class, "turret");
        blocker = hardwareMap.get(Servo.class, "blocker");
        leftflowerIntakeServo = hardwareMap.get(Servo.class, "flowey");


        // ======================================
        // MOTOR DIRECTIONS
        // ======================================

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);

        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        neoWindmill.setDirection(DcMotorSimple.Direction.REVERSE);


        // ======================================
        // ZERO POWER BEHAVIOR
        // ======================================

        frontRight.setZeroPowerBehavior(FLOAT);
        frontLeft.setZeroPowerBehavior(FLOAT);
        backRight.setZeroPowerBehavior(FLOAT);
        backLeft.setZeroPowerBehavior(FLOAT);

        intake.setZeroPowerBehavior(BRAKE);


        // ======================================
        // SERVO INITIALIZATION
        // ======================================

        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(0.165);

        turret.setPosition(TURRET_CENTER);

        leftflowerIntakeServo.setDirection(Servo.Direction.FORWARD);

        flowerPos = flowerHome();
        leftflowerIntakeServo.setPosition(flowerPos);


        // ======================================
        // LAUNCHER
        // ======================================

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5)
        );


        // ======================================
        // PEDRO PATHING
        // ======================================

        follower = Constants.create(hardwareMap);

        follower.setPose(
                new Pose(0, 0, Math.toRadians(0))
        );

        telemetry.addLine("Robot Initialized");
        telemetry.update();
    }


    // ==========================================
    // LOOP
    // ==========================================

    @Override
    public void loop() {

        // Panic stop
        if (gamepad1.square) {
            panicStop();
            return;
        }


        // ======================================
        // UPDATE LOCALIZATION
        // ======================================

        follower.update();

        Pose robotPose = follower.pose();


        // ======================================
        // DRIVETRAIN
        // ======================================

        double drive = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double turn = deadband(gamepad1.right_stick_x);

        double[] speeds = {
                drive + strafe + turn,
                drive - strafe - turn,
                drive - strafe + turn,
                drive + strafe - turn
        };

        normalizeSpeeds(speeds);

        frontLeft.setPower(speeds[0]);
        frontRight.setPower(speeds[1]);
        backLeft.setPower(speeds[2]);
        backRight.setPower(speeds[3]);


        // ======================================
        // RESET ROBOT POSITION
        // ======================================

        if (gamepad1.dpad_left) {

            follower.setPose(
                    new Pose(133.5, 133.5, Math.toRadians(0))
            );
        }


        // ======================================
        // SWITCH HIVE TARGET
        // ======================================

        if (gamepad1.dpad_right && !hiveWasPressed) {

            Hive = (Hive == hiveA) ? hiveB : hiveA;
        }

        hiveWasPressed = gamepad1.dpad_right;


        // ======================================
        // INTAKE
        // ======================================

        updateIntake();


        // ======================================
        // FLOWER INTAKE
        // ======================================

        if (gamepad1.dpad_down) {
            flowerPos = flowerHome() + flower90Deg();
        }
        else if (gamepad1.dpad_up) {
            flowerPos = flowerHome();
        }

        flowerPos = clamp(flowerPos, 0.0, 1.0);

        leftflowerIntakeServo.setPosition(flowerPos);


        // ======================================
        // TURRET AUTO ALIGN
        // ======================================

        double turretTarget = autoAlign();


        // ======================================
        // TELEMETRY
        // ======================================

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());

        telemetry.addData(
                "Robot Heading",
                getRobotHeading()
        );

        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addData(
                "Hive Target",
                Hive == hiveA ? "Hive A" : "Hive B"
        );

        telemetry.addData("Target Angle", getTheta());
        telemetry.addData("Turret Angle", getTurretAngle());
        telemetry.addData("Turret Position", turretTarget);
        telemetry.addData("Robot Heading", getRobotHeading());
        telemetry.addData("Field Angle", getTheta());
        telemetry.addData("Required Turret Angle", getTargetAngle());
        telemetry.addData("Turret Position", turret.getPosition());
        telemetry.addData("Robot X", follower.pose().x());
        telemetry.addData("Robot Y", follower.pose().y());

        telemetry.addData("Robot Heading", getRobotHeading());

        telemetry.addData("Hive X", Hive.x());
        telemetry.addData("Hive Y", Hive.y());

        telemetry.addData("Field Angle", getTheta());
        telemetry.addData("Turret Target Angle", getTargetAngle());

        telemetry.addData("Turret Servo Position", turret.getPosition());
        telemetry.addData("Flower Position", flowerPos);

        telemetry.update();
    }


    // ==========================================
    // INTAKE CONTROL
    // ==========================================

    private void updateIntake() {

        if (gamepad1.left_trigger > 0.05) {

            intakeLatchedOn = true;
            stopIntake = false;

            intake.setPower(1);
            neoWindmill.setPower(0.6);

        }
        else if (gamepad1.right_trigger > 0.05) {

            intakeLatchedOn = false;
            stopIntake = true;

            intake.setPower(-1);
            neoWindmill.setPower(-1);

        }
        else if (stopIntake) {

            intake.setPower(0);
            neoWindmill.setPower(0.6);

        }
        else if (intakeLatchedOn) {

            intake.setPower(1);
            neoWindmill.setPower(0.6);

        }
        else {

            intake.setPower(0);
            neoWindmill.setPower(0);
        }
    }


    // ==========================================
    // TURRET METHODS
    // ==========================================

    // Robot heading in degrees
    public double getRobotHeading() {

        return Math.toDegrees(
                follower.pose().heading()
        );
    }


    // Turret commanded angle relative to center
    public double getTurretAngle() {

        return ((turret.getPosition() - TURRET_CENTER)
                / TICKS_PER_REV) * 360;
    }


    // Field angle from robot to Hive
    public double getTheta() {

        Pose robotPose = follower.pose();

        double dx = Hive.x() - robotPose.x();
        double dy = Hive.y() - robotPose.y();

        return Math.toDegrees(Math.atan2(dy, dx));
    }


    // Required turret angle relative to robot
    public double getTargetAngle() {

        double targetAngle = getTheta() - getRobotHeading();

        // Normalize to -180 to 180
        return ((targetAngle + 180) % 360 + 360) % 360 - 180;
    }

    public double autoAlign() {

        double targetAngle = getTargetAngle();

        double targetPosition = TURRET_CENTER
                + (targetAngle / 360.0) * TICKS_PER_REV;

        targetPosition = clamp(targetPosition, 0.0, 1.0);

        turret.setPosition(targetPosition);

        return targetPosition;
    }

    // Hold current turret position
    public void stopTurret() {

        turret.setPosition(turret.getPosition());
    }


    // ==========================================
    // DRIVE METHODS
    // ==========================================

    private void normalizeSpeeds(double[] speeds) {

        double max = 1.0;

        for (double speed : speeds) {
            max = Math.max(max, Math.abs(speed));
        }

        if (max > 1.0) {

            for (int i = 0; i < speeds.length; i++) {
                speeds[i] /= max;
            }
        }
    }


    // Ignore small joystick movements
    private static double deadband(double value) {

        return Math.abs(value) < STICK_DEADBAND ? 0 : value;
    }


    // Keep values within a specified range
    private static double clamp(
            double value,
            double min,
            double max
    ) {

        return Math.max(min, Math.min(max, value));
    }


    // ==========================================
    // PANIC STOP
    // ==========================================

    private void panicStop() {

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        launcher.setVelocity(0);

        intake.setPower(0);
        neoWindmill.setPower(0);

        intakeLatchedOn = false;
        stopIntake = false;

        stopTurret();

        telemetry.addData(
                "PANIC STOP",
                "Release square to resume"
        );

        telemetry.update();
    }
}
