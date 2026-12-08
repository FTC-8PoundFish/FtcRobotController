package org.firstinspires.ftc.teamcode;
import com.pedropathing.follower.Follower;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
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
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.HashSet;
import java.util.Set;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static org.firstinspires.ftc.config.FlowerConfig.flowerHome;
import static org.firstinspires.ftc.config.GardenConfig.*;
import static org.firstinspires.ftc.config.TurretConfig.*;
import static org.firstinspires.ftc.config.TurretConfig.forward;

/*
 * Shared part of the garden autos (SingleShot, Twice_The_Fun):
 *   drive to shootPose, spin up, open the blocker when at speed (or after MaxBlockerWaitTime)
 *   shoot for SHOOT_END_MS after the blocker opens, then drive to the garden approach
 *   1s later drive into the garden and jiggle
 * Hive tip: if the Limelight sees a tag 34-41 before the blocker opens, and after it opens
 * that tag disappears or its angle changes by more than TIP_ANGLE_DEG (the hive tipped),
 * shooting ends right away and the garden steps start then.
 * Once shooting is over, every loop also calls afterGarden(), where each subclass decides
 * what to do next (shoot again from a second pose, or park).
 * Tunables (SHOOT_HEADING, GARDEN_*, TIP_*) are in GardenConfig, tunable on FTC Dashboard.
 */
public abstract class GardenAutoBase extends OpMode {
    protected long startTime;
    private int shootHeadingUsed = SHOOT_HEADING;

    private boolean launch_Done = false;
    private boolean stopped = false;
    protected Follower follower;
    protected final PoseFactory p = PoseFactory.degrees();
    private final Pose shootPose = p.of(144-forward, 48, shootHeadingUsed);

    private final Pose startPose = p.of(144, 48, 0);
    protected final Pose park = p.of(GARDEN_PARK_X, GARDEN_PARK_Y, 0);
    protected final Pose gardenPose = p.of(144,0,0);
    private final Pose gardenAproach = p.of(130,0,0);

    // shootPose is set when INIT is pressed, so change SHOOT_HEADING or forward on the
    // dashboard before INIT.

    protected DcMotorEx launcher = null;
    private DcMotor intake = null;
    // Flower positions come from FlowerConfig (tunable on FTC Dashboard), same as DriveTest.
    private Servo flowerIntakeServo = null;
    // Gate in front of the launcher, same as DriveTest: 0.3 = open (shooting), 0 = closed.
    protected Servo blocker = null;
    protected DcMotor neoWindmill = null;
    protected double intakePower;

    // Which step of the auto we're in; shown every loop.
    protected String phase = "waiting for start";

    private GoBildaPinpointDriver odo;

    // Shooting lasts SHOOT_END_MS from when the blocker first opens; a hive tip ends it
    // earlier. The garden approach starts at gardenStartMs, the drive into the garden 1s later.
    // Until the blocker opens, gardenStartMs is NOT_YET (far in the future).
    private static final long SHOOT_END_MS = 3_000;
    private static final long NOT_YET = Long.MAX_VALUE / 2;  // /2 so "+ GARDEN_APPROACH_MS" can't overflow
    private static final long GARDEN_APPROACH_MS = 1_000;
    private long gardenStartMs = NOT_YET;

    // Hive tip detection with the Limelight (AprilTag pipeline, same as AutoShootSecond).
    private static final int APRILTAG_PIPELINE = 1;
    private static final int RED_TIP_TAG_MIN = 34, RED_TIP_TAG_MAX = 37;
    private static final int BLUE_TIP_TAG_MIN = 42, BLUE_TIP_TAG_MAX = 45;
    private Limelight3A limelight;
    private int tipTagId = -1;            // the tag we track, -1 until one is seen
    private boolean tagVisible = false;   // tipTagId seen this loop
    private double tagTx, tagTy;          // its angles this loop (degrees)
    private double baseTx, baseTy;        // its angles just before the blocker opened
    private boolean blockerOpened = false;
    private boolean hiveTipped = false;

    // True if a tag 34-41 was seen before shooting and the hive did NOT tip by the time we
    // left for the garden. (Tip checks stop when shooting ends, so this is fixed after that.)
    protected boolean tagSeenAndNoTip() {
        return tipTagId >= 0 && !hiveTipped;
    }

    // Straight from the garden to park would cut through the middle garden, so first drive
    // to (x - 30, GARDEN_AROUND_Y), then over to park.
    protected Command parkAroundGarden() {
        Pose here = follower.pose();
        Pose from = p.of(here.x(), here.y(), Math.toDegrees(here.heading()));
        Pose around = p.of(here.x() - 30, GARDEN_AROUND_Y, 0);
        return sequential(
                follow(follower, line(from, around).linear(from, around)),
                follow(follower, line(around, park).linear(around, park)));
    }
    private long tipSinceMs = -1;         // when the tip condition started, -1 = not now
    private String tipStatus = "no tag 34-41 seen";

    /**
     * Called every loop once the 6s shooting window is over, after the shared garden
     * steps. elapsedMs is the time since PLAY.
     */
    protected abstract void afterGarden(long elapsedMs);

    private Path toGardenAproach(){
        return line(shootPose,gardenAproach).linear(shootPose, gardenAproach);
    }
    private Path toGarden(){
        return line(gardenAproach,gardenPose).linear(gardenAproach,gardenPose);
    }
    private Path startToShoot() {
        return line(startPose, shootPose).linear(startPose, shootPose);
    }

    private static boolean samePose(Pose a, Pose b) {
        return a.x() == b.x() && a.y() == b.y() && a.heading() == b.heading();
    }

    // Cancel whatever command is running, stop the drivetrain, and start the given command.
    protected void switchTo(Command command) {
        Scheduler.reset();  // cancel whatever command is still running
        follower.stop();    // and stop the drivetrain from following its path
        schedule(command);
    }

    // Drive into the garden, then rock back and forth around wherever the robot stopped.
    private Command gardenAndJiggle() {
        return sequential(
                race(follow(follower, toGarden()), waitMs(GARDEN_DRIVE_MAX_MS)),
                instant(() -> phase = "jiggling in garden"),
                lazy(this::jiggle),
                instant(() -> phase = "in garden"));
    }

    private Command jiggle() {
        Pose here = follower.pose();
        double heading = here.heading();
        Pose anchor = p.of(here.x(), here.y(), Math.toDegrees(heading));
        Pose back = p.of(
                here.x() - GARDEN_JIGGLE_INCHES * Math.cos(heading),
                here.y() - GARDEN_JIGGLE_INCHES * Math.sin(heading),
                Math.toDegrees(heading));
        return repeat(
                sequential(
                        race(follow(follower, line(anchor, back).linear(anchor, back)),
                                waitMs(GARDEN_JIGGLE_HALF_MS)),
                        race(follow(follower, line(back, anchor).linear(back, anchor)),
                                waitMs(GARDEN_JIGGLE_HALF_MS))),
                GARDEN_JIGGLE_TIMES);
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        limelight.stop();
    }

    // The hive tags (34-41) the Limelight sees right now, for later checks (Twice_The_Fun).
    protected Set<Integer> visibleHiveTags() {
        Set<Integer> ids = new HashSet<>();
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return ids;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if ((id >= RED_TIP_TAG_MIN && id <= RED_TIP_TAG_MAX) ||  (id >= BLUE_TIP_TAG_MIN && id <= BLUE_TIP_TAG_MAX)){
                ids.add(id);
            }
        }
        return ids;
    }

    // Reads the Limelight: picks the first tag 34-37 to track, then each loop records
    // whether that tag is visible and its tx / ty.
    private void updateTag() {
        tagVisible = false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < RED_TIP_TAG_MIN || (id > RED_TIP_TAG_MAX && id < BLUE_TIP_TAG_MIN))  {
                continue;
            }
            if (tipTagId < 0) {
                tipTagId = id;
            }
            if (id == tipTagId) {
                tagVisible = true;
                tagTx = tag.getTargetXDegrees();
                tagTy = tag.getTargetYDegrees();
                return;
            }
        }
    }

    // Called every shooting loop. Before the blocker opens, keeps the tag's angles as the
    // baseline. After it opens, if the tag is gone or has moved more than TIP_ANGLE_DEG for
    // TIP_CONFIRM_MS in a row, the hive tipped: end shooting now.
    private void checkHiveTip(long elapsed) {
        if (tipTagId < 0) {
            return;  // no tag seen before shooting: keep the normal timing
        }
        if (hiveTipped) {
            // Already decided. Must not set gardenStartMs again: re-setting it to "now"
            // every loop meant elapsed > gardenStartMs was never true, so the robot never
            // left for the garden.
            return;
        }
        if (!blockerOpened) {
            if (tagVisible) {
                baseTx = tagTx;
                baseTy = tagTy;
                tipStatus = String.format("tag %d baseline tx %.1f ty %.1f", tipTagId, baseTx, baseTy);
            }
            return;
        }
        String reason = null;
        if (!tagVisible) {
            reason = "tag " + tipTagId + " gone";
        } else if (Math.abs(tagTx - baseTx) > TIP_ANGLE_DEG || Math.abs(tagTy - baseTy) > TIP_ANGLE_DEG) {
            reason = String.format("tag %d moved (tx %.1f->%.1f, ty %.1f->%.1f)",
                    tipTagId, baseTx, tagTx, baseTy, tagTy);
        }
        if (reason == null) {
            tipSinceMs = -1;
            tipStatus = String.format("tag %d steady (tx %.1f, ty %.1f)", tipTagId, tagTx, tagTy);
            return;
        }
        if (tipSinceMs < 0) {
            tipSinceMs = elapsed;
        }
        tipStatus = reason + " for " + (elapsed - tipSinceMs) + "ms";
        if (elapsed - tipSinceMs >= TIP_CONFIRM_MS) {
            gardenStartMs = elapsed;
            tipStatus = "HIVE TIPPED at " + elapsed + "ms: " + reason;
            hiveTipped = true;
        }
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
        // Flower setup, copied from DriveTest; start at the base (home) position.
        flowerIntakeServo = hardwareMap.get(Servo.class, "flowey");
        flowerIntakeServo.setDirection(Servo.Direction.FORWARD);
        flowerIntakeServo.setPosition(flowerHome());
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(BlockerBase);
        launcher =hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(BRAKE);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
    }

    @Override
    public void init_loop() {
        updateTag();
        telemetry.addData("Hive tag 34-41", tagVisible
                ? String.format("%d, tx %.1f, ty %.1f", tipTagId, tagTx, tagTy) : "not in view");
        telemetry.update();
    }

    @Override
    public void start() {
        startTime = System.currentTimeMillis();
        // With forward = 0 and SHOOT_HEADING = 0 we already start at shootPose, so don't
        // build or follow a zero-length path.
        if (!samePose(startPose, shootPose)) {
            schedule(follow(follower, startToShoot()));
        }
        int speed = TurretVelocity;
        if (speed < 100) {
            throw new RuntimeException("wrong speed " + speed);
        }
        launcher.setVelocity(speed);
        phase = "driving to shootPose: " + speed + ":" + shootPose;
    }

    @Override
    public void loop() {
        intake.setPower(1);
        neoWindmill.setPower(0.4);

        follower.update();
        Scheduler.execute();

        long elapsed = System.currentTimeMillis() - startTime;
        telemetry.addData("Phase", phase);
        telemetry.addData("Time (s)", "%.1f", elapsed / 1000.0);
        telemetry.addData("Launcher", "target %d,actual %.0f",
                TurretVelocity, launcher.getVelocity());
        telemetry.addData("Shoot heading (deg)", "using %d (dashboard now %d)",
                shootHeadingUsed, SHOOT_HEADING);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());

        if (!launch_Done) {
            updateTag();
            checkHiveTip(elapsed);
        }
        telemetry.addData("Hive tip", tipStatus);

        if (elapsed >= gardenStartMs) {
            launcher.setVelocity(0);
            neoWindmill.setPower(0);
            launcher.setPower(0);
            if (!launch_Done) {
                launch_Done = true;
                blocker.setPosition(BlockerBase);
                phase = "driving to garden approach";
                schedule(follow(follower, toGardenAproach()));
            }
            // Checked every loop (not just once above) so it actually fires on time.
            if (!stopped && elapsed > gardenStartMs + GARDEN_APPROACH_MS) {
                stopped = true;
                phase = "driving into garden";
                Constants.foresightConfig.maxPathSpeed.set(1.0);
                switchTo(gardenAndJiggle());
                Constants.foresightConfig.maxPathSpeed.set(20.0);
            }
            afterGarden(elapsed);
            // Without this the Driver Station screen froze at the 10s mark.
            telemetry.update();
            return;
        }

        if (!launch_Done) {
            phase = "shooting";
            boolean atSpeed = Math.abs(Math.abs(launcher.getVelocity()) - Math.abs(TurretVelocity))
                    <= Math.abs(TurretGap);
            // Shooting starts at PLAY, so if the launcher still isn't at speed
            // MaxBlockerWaitTime ms after PLAY, shoot anyway.
            boolean waitedLongEnough = elapsed >= MaxBlockerWaitTime;
            if (atSpeed || waitedLongEnough) {
                telemetry.addLine(atSpeed ? "Blocker Opening"
                        : "Blocker Opening (not at speed, waited " + elapsed + "ms)");
                blocker.setPosition(BlockerOpen);
                neoWindmill.setPower(1);
                if (!blockerOpened) {
                    // First time open: shoot for SHOOT_END_MS from now (unless the hive tips).
                    blockerOpened = true;
                    gardenStartMs = elapsed + SHOOT_END_MS;
                }
            }
        }
        telemetry.update();
    }
}
