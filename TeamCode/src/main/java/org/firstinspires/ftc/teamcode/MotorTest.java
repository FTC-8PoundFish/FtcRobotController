package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/*
 * Drivetrain check: spin one wheel at a time to find a motor that is reversed, on the wrong
 * port, weak, or dragging. Prop the robot up so the wheels are off the floor.
 *
 * Hold a button to spin that wheel FORWARD (it should roll the robot forward):
 *   X (square)   = leftFront      Y (triangle) = rightFront
 *   A (cross)    = leftBack       B (circle)   = rightBack
 *   right trigger = all four forward (robot should drive straight)
 *   left bumper held = run backward instead
 *
 * Directions are the same as Constants.java and TrueDrive, so this tests the real setup.
 * Telemetry shows each motor's power and encoder ticks: a wheel that turns but whose ticks
 * don't change has no encoder cable, and a wheel with far fewer ticks than the others at the
 * same power is weak or dragging.
 */
@TeleOp(name = "MotorTest", group = "OpMode")
public class MotorTest extends OpMode {
    private static final double TEST_POWER = 0.3;

    private DcMotor leftFront, rightFront, leftBack, rightBack;
    private DcMotor[] motors;
    private final String[] names = {"leftFront", "rightFront", "leftBack", "rightBack"};
    private final int[] startTicks = new int[4];

    @Override
    public void init() {
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        // Same directions as Constants.java / TrueDrive.
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        motors = new DcMotor[]{leftFront, rightFront, leftBack, rightBack};
        for (DcMotor m : motors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        telemetry.addLine("Prop the robot up, then press PLAY.");
        telemetry.addLine("X=leftFront  Y=rightFront  A=leftBack  B=rightBack");
        telemetry.addLine("RT=all four  hold LB=backward");
    }

    @Override
    public void start() {
        for (int i = 0; i < 4; i++) {
            startTicks[i] = motors[i].getCurrentPosition();
        }
    }

    @Override
    public void loop() {
        boolean all = gamepad1.right_trigger > 0.5;
        boolean[] on = {
                gamepad1.x || all,
                gamepad1.y || all,
                gamepad1.a || all,
                gamepad1.b || all
        };
        double power = gamepad1.left_bumper ? -TEST_POWER : TEST_POWER;

        // Press both bumpers to reset the tick counters.
        if (gamepad1.left_bumper && gamepad1.right_bumper) {
            for (int i = 0; i < 4; i++) {
                startTicks[i] = motors[i].getCurrentPosition();
            }
        }

        telemetry.addLine("X=leftFront  Y=rightFront  A=leftBack  B=rightBack");
        telemetry.addLine("RT=all four  hold LB=backward  LB+RB=reset ticks");
        for (int i = 0; i < 4; i++) {
            motors[i].setPower(on[i] ? power : 0);
            DcMotor m = motors[i];
            telemetry.addData(names[i], "power %.2f, ticks %d, port %d, %s",
                    m.getPower(), m.getCurrentPosition() - startTicks[i],
                    m.getPortNumber(), m.getDirection());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        for (DcMotor m : motors) {
            m.setPower(0);
        }
    }
}
