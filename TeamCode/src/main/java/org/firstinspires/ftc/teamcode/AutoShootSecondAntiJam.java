package org.firstinspires.ftc.teamcode;
import com.pedropathing.follower.Follower;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import static org.firstinspires.ftc.config.AntiJamConfig.INTAKE_JAM_AMPS;
import static org.firstinspires.ftc.config.AntiJamConfig.INTAKE_SPINUP_MS;
import static org.firstinspires.ftc.config.AntiJamConfig.INTAKE_UNJAM_REVERSE_MS;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.function.LongSupplier;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static org.firstinspires.ftc.config.FlowerConfig.flower90Deg;
import static org.firstinspires.ftc.config.FlowerConfig.flowerHome;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_SHOOT;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_SHOOT_TIME;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_PARK_RESERVE_MS;
import static org.firstinspires.ftc.config.SecondConfig.SHOOT_TIME;
import static org.firstinspires.ftc.config.SecondConfig.EARLY_TAG_MS;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_JIGGLE_HALF_MS;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_JIGGLE_INCHES;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_JIGGLE_STOP_MS;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_FLOWER_DOWN_MS;
import static org.firstinspires.ftc.config.SecondConfig.SECOND_FLOWER_Y;
import static org.firstinspires.ftc.config.TurretConfig.*;
import static org.firstinspires.ftc.config.TurretConfig.forward;


/*
 * Shared code for AutoShootRED and AutoShootBLUE. The only difference between them is which
 * AprilTags they wait for (allianceName() / isOurTag()).
 * Tunables are in SecondConfig (tunable on FTC Dashboard).
 */
//
// AutoShootSecondAntiJam: identical to AutoShootSecond, plus an intake anti-jam (same as
// TrueDriveAntiJam): after INTAKE_SPINUP_MS of running forward, if the intake goes over
// INTAKE_JAM_AMPS it reverses for INTAKE_UNJAM_REVERSE_MS, then goes forward again, repeating
// until the jam clears.
@Autonomous(name = "AutoShootSecondAntiJam", group = "OpMode")
public class AutoShootSecondAntiJam extends OpMode {
    // Intake anti-jam (see runIntakeWithAntiJam()).
    // INTAKE_JAM_AMPS, INTAKE_SPINUP_MS, INTAKE_UNJAM_REVERSE_MS come from AntiJamConfig
    // (shared with TrueDriveAntiJam).
    private boolean intakeReversing = false;
    private long intakeStateSinceMs = -1;  // when the current forward/reverse phase started
    private int intakeJamCount = 0;

    // Replaces AutoShootSecond's "intake.setPower(1)" every loop: forward, except reversing
    // briefly whenever the intake is over the current alert (after the spin-up period).
    private void runIntakeWithAntiJam() {
        long nowMs = System.currentTimeMillis();
        if (intakeStateSinceMs < 0) {
            intakeStateSinceMs = nowMs;  // first loop: start the spin-up period
        }
        boolean overCurrent = intake.isOverCurrent();
        if (intakeReversing) {
            if (nowMs - intakeStateSinceMs >= INTAKE_UNJAM_REVERSE_MS) {
                // Try forward again; the spin-up period ignores the restart spike.
                intakeReversing = false;
                intakeStateSinceMs = nowMs;
            }
        } else if (nowMs - intakeStateSinceMs >= INTAKE_SPINUP_MS && overCurrent) {
            // Jammed: back off briefly.
            intakeReversing = true;
            intakeStateSinceMs = nowMs;
            intakeJamCount++;
        }
        intake.setPower(intakeReversing ? -1 : 1);
        telemetry.addData("Intake", "%s, %.2f A (alert %.1f A, over %b), jams cleared %d",
                intakeReversing ? "UNJAM_REVERSE" : "FORWARD", intake.getCurrent(CurrentUnit.AMPS),
                INTAKE_JAM_AMPS, overCurrent, intakeJamCount);
    }


    private long startTime;

    private boolean launching = false;
    // Time (ms after start) the MaxBlockerWaitTime fallback counts from; set in shoot().
    private long blockerWaitFromMs = 0;
    // True once the second shot starts; it uses TurretAutoSecondVelocity instead of TurretVelocity.
    private boolean secondShot = false;

    // Launcher target for the current shot (read live, so dashboard changes apply).
    private int shotVelocity() {
        return secondShot ? TurretAutoSecondVelocity : TurretVelocity;
    }
    // SECOND_SHOOT as read at shootPose; also decides whether we go to the flower after.
    private boolean shooting = false;
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(144, 84, 0);
    // y from SecondConfig.SECOND_FLOWER_Y (FTC Dashboard), read when INIT is pressed.
    private final Pose flowerPose = p.of(124, SECOND_FLOWER_Y, 0);
    // move forward for 0 inches to shoot (shoot from startPose)
    private final Pose shootPose = p.of(144 - forward, 84, 0);
    private final Pose park = p.of(131, 135, 0);
    private final Pose twiceTheFun = p.of(135,110, 33);

    private DcMotorEx launcher = null;
    private DcMotorEx intake = null;
    // Flower positions come from FlowerConfig (tunable on FTC Dashboard), same as DriveTest.
    private Servo flowerIntakeServo = null;
    // Gate in front of the launcher, same as DriveTest: 0.3 = open (shooting), 0 = closed.
    private Servo blocker = null;
    private DcMotor neoWindmill = null;
    double intakePower;

    private GoBildaPinpointDriver odo;


    public static int Launcher_Velocity = 0;

    // Set by each step of autoRoutine() and shown every loop.
    private String autoStage = "waiting for start";

    // Start shooting as soon as the Limelight sees one of our alliance's tags (isOurTag()).
    // If it still hasn't shown up when less than PARK_RESERVE_MS of the auto is left, skip
    // shooting and just park.
    private static final int APRILTAG_PIPELINE = 1;
    // The autonomous period is 30s. Once less than PARK_RESERVE_MS is left we head straight
    // to park so we make it in time.
    private static final long AUTO_LENGTH_MS = 30_000;
    private static final long PARK_RESERVE_MS = 8_000;
    // When the tag was seen (ms after start), compared against SecondConfig.EARLY_TAG_MS.
    private long tagSeenAtMs = -1;
    // From the BIOBUZZ manual (9.9): each color has two CELLs with a cluster of 4 tags each.
    //   red:  30-33 (far from audience), 34-37 (audience side)
    //   blue: 38-41 (audience side),     42-45 (far from audience)
    // Accept both clusters of our color, in case the robot sees the other cell or the
    // stickers are swapped between cells.
    protected static final int RED_TAG_MIN = 30, RED_TAG_MAX = 33;
    protected static final int BLUE_TAG_MIN = 38, BLUE_TAG_MAX = 41;
    private Limelight3A limelight;
    private boolean watchingForNewTag = false;
    private int newTagId = -1;

    // Whether this AprilTag ID is one of the tags we wait for before shooting.
    protected boolean isOurTag(int id) {
        return (id >= RED_TAG_MIN && id <= RED_TAG_MAX) || (id >= BLUE_TAG_MIN && id <= BLUE_TAG_MAX);
    }


    private Path startToShoot() {
        return line(startPose, shootPose).linear(startPose, shootPose);
    }
    private Path toFlower(){
        return line(shootPose,flowerPose).linear(shootPose,flowerPose);
    }
    private Path flowerToPark() {
        return line(flowerPose, park).linear(flowerPose, park);
    }
    private Path shootToPark() {
        return line(shootPose, park).linear(shootPose, park);
    }
    // No tag seen: step NO_TAG_FORWARD_INCHES forward from shootPose before parking.
    private static final double NO_TAG_FORWARD_INCHES = 10;
    private final Pose noTagStep = p.of(shootPose.x() - NO_TAG_FORWARD_INCHES, shootPose.y(), 0);
    private Path shootToNoTagStep() {
        return line(shootPose, noTagStep).linear(shootPose, noTagStep);
    }
    private Path noTagStepToPark() {
        return line(noTagStep, park).linear(noTagStep, park);
    }
    private Path secondShot() {
        return line(flowerPose, twiceTheFun).linear(flowerPose, twiceTheFun);
    }

    private Path twiceThePark(){
        return line(twiceTheFun,park).linear(twiceTheFun,park);
    }

    private long msLeft() {
        return AUTO_LENGTH_MS - (System.currentTimeMillis() - startTime);
    }

    private boolean lowOnTime() {
        return msLeft() < PARK_RESERVE_MS;
    }

    // Shoot for SHOOT_TIME at the SecondConfig launcher speed, then stop the launcher.
    // Built fresh each time.
    // fromTag: true for the first shot, where the MaxBlockerWaitTime fallback counts from when
    // our AprilTag was seen; false (second shot) counts from when this shooting stage starts.
    private Command shoot(String label, LongSupplier time, boolean fromTag) {
        return sequential(
                instant(() -> {
                    secondShot = !fromTag;
                    launcher.setVelocity(shotVelocity());
                    long now = System.currentTimeMillis() - startTime;
                    blockerWaitFromMs = fromTag && tagSeenAtMs >= 0 ? tagSeenAtMs : now;
                    launching = true;
                }),
                // Built when reached, so dashboard changes and the time left on the clock apply.
                lazy(() -> {
                    long ms = time.getAsLong();
                    autoStage = label + ":" + shotVelocity() + " for " + ms + "ms";
                    return waitMs(ms);
                }),
                instant(() -> {
                    launching = false;
                    launcher.setVelocity(0);
                    blocker.setPosition(BlockerBase);
                }));
    }

    // shootPose -> flower, lower it, jiggle, raise it. Ends at flowerPose. Built fresh each time.
    private Command flowerTrip() {
        return sequential(
                instant(() -> {
                    autoStage = "going to flower";
                    // Intake on, same as left_trigger in DriveTest.
                    intake.setPower(1);
                }),
                follow(follower, toFlower()),
                instant(() -> {
                    // Flower down, same as dpad_down in DriveTest.
                    double flowerDown = Math.max(0.0, Math.min(1.0, flowerHome() + flower90Deg()));
                    flowerIntakeServo.setPosition(flowerDown);
                    flowerIntakeServo.setPosition(flowerDown);
                    autoStage = "lowering flower to: " + flowerDown;
                }),
                // Servos don't report position, so give them time to get all the way down.
                lazy(() -> waitMs(SECOND_FLOWER_DOWN_MS)),
                instant(() -> autoStage = "jiggling at flower"),
                lazy(this::jiggle),
                instant(() -> {
                    // Flower back up to home, same as dpad_up in DriveTest.
                    flowerIntakeServo.setPosition(flowerHome());
                }));
    }

    // Drive from shootPose straight to park, no stops. Built fresh each time.
    private Command parkFromShoot(String why) {
        return sequential(
                instant(() -> autoStage = "parking (" + why + ")"),
                follow(follower, shootToPark()));
    }

    private static boolean samePose(Pose a, Pose b) {
        return a.x() == b.x() && a.y() == b.y() && a.heading() == b.heading();
    }

    // One rock from wherever the robot is now: drive forward SECOND_JIGGLE_INCHES, stop for
    // SECOND_JIGGLE_STOP_MS, drive back. Built when it starts, so it uses the robot's actual
    // pose and the current dashboard values.
    private Command jiggle() {
        Pose here = follower.pose();
        double heading = here.heading();
        Pose anchor = p.of(here.x(), here.y(), Math.toDegrees(heading));
        Pose ahead = p.of(
                here.x() + SECOND_JIGGLE_INCHES * Math.cos(heading),
                here.y() + SECOND_JIGGLE_INCHES * Math.sin(heading),
                Math.toDegrees(heading));
        return sequential(
                race(follow(follower, line(anchor, ahead).linear(anchor, ahead)),
                        waitMs(SECOND_JIGGLE_HALF_MS)),
                waitMs(SECOND_JIGGLE_STOP_MS),
                race(follow(follower, line(ahead, anchor).linear(ahead, anchor)),
                        waitMs(SECOND_JIGGLE_HALF_MS)));
    }


    // Absolute difference between the robot's heading and target (radians), in degrees.
    private double headingErrorDeg(double target) {
        double diff = follower.pose().heading() - target;
        diff = Math.atan2(Math.sin(diff), Math.cos(diff));  // wrap to -pi..pi
        return Math.abs(Math.toDegrees(diff));
    }

    // The whole auto. Each step starts as soon as the previous one finishes.
    private Command autoRoutine() {
        // With forward = 0 we already start at shootPose, so don't build or follow a
        // zero-length path.
        Command driveToShoot = samePose(startPose, shootPose)
                ? instant(() -> autoStage = "already at shootPose")
                : follow(follower, startToShoot());
        Command flowerThenPark = sequential(
                flowerTrip(),
                instant(() -> autoStage = "parking"),
                follow(follower, flowerToPark()));
        // AutoShootTwice's route: flower, to twiceTheFun, shoot again, park.
        Command flowerThenShootAgain = sequential(
                flowerTrip(),
                instant(() -> autoStage = "going to twiceTheFun for second shot"),
                follow(follower, secondShot()),
                // Shoot for at least SECOND_SHOOT_TIME, and keep going until only
                // SECOND_PARK_RESERVE_MS of the 30s is left for parking.
                shoot("second shot", () -> Math.max(SECOND_SHOOT_TIME, msLeft() - SECOND_PARK_RESERVE_MS), false),
                // secondShot() ends at twiceTheFun, not shootPose, so park from there.
                instant(() -> autoStage = "parking (after second shot)"),
                follow(follower, twiceThePark()));
        // Tag seen: shoot, then go to the flower if there's time (and SECOND_SHOOT is on),
        // otherwise park straight from shootPose.
        Command shootThenContinue = sequential(
                driveToShoot,
                lazy(() -> {
                    shooting = SECOND_SHOOT;
                    if (shooting) {
                        return shoot("launching tag " + newTagId, () -> SHOOT_TIME, true);
                    }
                    autoStage = "not shooting (SECOND_SHOOT off), waiting " + SHOOT_TIME + "ms";
                    return waitMs(SHOOT_TIME);
                }),
                lazy(() -> {
                    if (!shooting) {
                        return parkFromShoot("no flower, SECOND_SHOOT off");
                    }
                    if (lowOnTime()) {
                        return parkFromShoot("only " + msLeft() + "ms left, skipping flower");
                    }
                    if (tagSeenAtMs < EARLY_TAG_MS) {
                        return flowerThenShootAgain;
                    }
                    return flowerThenPark;
                }));
        // Tag never seen before time ran low: don't shoot, drive straight through to park.
        // First move NO_TAG_FORWARD_INCHES forward (away from the wall, same direction as
        // "forward" to shootPose) so the drive to park doesn't hit the flower.
        Command noTagPark = sequential(
                instant(() -> autoStage = "no tag, parking without shooting"),
                driveToShoot,
                instant(() -> autoStage = "no tag: forward " + NO_TAG_FORWARD_INCHES + "in, then park"),
                follow(follower, shootToNoTagStep()),
                follow(follower, noTagStepToPark()));
        return sequential(
                instant(() -> {
                    watchingForNewTag = true;  // loop() sets newTagId when that tag shows up
                    autoStage = "waiting for AprilTag";
                }),
                waitUntil(() -> newTagId >= 0 || lowOnTime()),
                instant(() -> {
                    watchingForNewTag = false;
                    if (newTagId >= 0) {
                        tagSeenAtMs = System.currentTimeMillis() - startTime;
                    }
                }),
                lazy(() -> newTagId >= 0 ? shootThenContinue : noTagPark),
                instant(() -> {
                    intake.setPower(0);
                    autoStage = "parked";
                })
        );
    }


    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        limelight.stop();
    }

    // Returns the first visible tag where isOurTag(id) is true, or -1. While autoRoutine() is
    // waiting for a tag, the first one found is latched into newTagId.
    private int updateTags() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return -1;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (isOurTag(id)) {
                if (watchingForNewTag && newTagId < 0) {
                    newTagId = id;
                }
                return id;
            }
        }
        return -1;
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        neoWindmill = hardwareMap.get(DcMotor.class, "NEO");
        neoWindmill.setDirection(DcMotorSimple.Direction.REVERSE);
        neoWindmill.setPower(0);
        // Intake and flower setup, copied from DriveTest.
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setZeroPowerBehavior(BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // isOverCurrent() turns true above this current; used by the anti-jam.
        intake.setCurrentAlert(INTAKE_JAM_AMPS, CurrentUnit.AMPS);
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(BlockerBase);
        flowerIntakeServo = hardwareMap.get(Servo.class, "flowey");
        flowerIntakeServo.setDirection(Servo.Direction.FORWARD);
        telemetry.addData(
                "Speed",
                "target (%d), flower_left (%f)",
                TurretVelocity,
                flowerIntakeServo.getPosition());
        telemetry.update();

        flowerIntakeServo.setPosition(flowerHome());
        launcher =hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
    }

    @Override
    public void init_loop() {
        int id = updateTags();
        telemetry.addData("Our tag in view", id >= 0 ? "yes, " + id : "no");
        telemetry.update();
    }

    @Override
    public void start() {
        startTime = System.currentTimeMillis();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        neoWindmill.setPower(0.4);
        launcher.setVelocity(shotVelocity());
        runIntakeWithAntiJam();  // AutoShootSecond: intake.setPower(1)

        follower.update();
        updateTags();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Auto stage", autoStage);
        telemetry.addData("Time (s)", "%.1f", (System.currentTimeMillis() - startTime) / 1000.0);
        telemetry.addData("New tag", newTagId >= 0
                ? newTagId + " at " + tagSeenAtMs + "ms" + (tagSeenAtMs < EARLY_TAG_MS ? " (early: shoot twice)" : "")
                : "none");

        if (launching) {
            boolean atSpeed = Math.abs(Math.abs(launcher.getVelocity()) - Math.abs(shotVelocity()))
                    <= Math.abs(TurretGap);
            // If the launcher still isn't at speed MaxBlockerWaitTime ms after blockerWaitFromMs
            // (first shot: tag seen; second shot: stage start), launch anyway.
            long msWaited = (System.currentTimeMillis() - startTime) - blockerWaitFromMs;
            boolean waitedLongEnough = msWaited >= MaxBlockerWaitTime;
            if (atSpeed || waitedLongEnough) {
                telemetry.addLine(atSpeed ? "Blocker Opening"
                        : "Blocker Opening (not at speed, waited " + msWaited + "ms)");
                blocker.setPosition(BlockerOpen);
                neoWindmill.setPower(1);
            }
        }
        telemetry.update();
    }
}

