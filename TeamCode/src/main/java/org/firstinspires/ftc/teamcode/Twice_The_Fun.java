package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.HashSet;
import java.util.Set;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static org.firstinspires.ftc.config.GardenConfig.CHECK_DRIVE_MAX_MS;
import static org.firstinspires.ftc.config.GardenConfig.CHECK_LOOK_MS;
import static org.firstinspires.ftc.config.GardenConfig.CHECK_MIN_TAGS;
import static org.firstinspires.ftc.config.GardenConfig.CHECK_POSE_HEADING;
import static org.firstinspires.ftc.config.GardenConfig.CHECK_POSE_X;
import static org.firstinspires.ftc.config.GardenConfig.CHECK_POSE_Y;
import static org.firstinspires.ftc.config.GardenConfig.SECOND_POSE_HEADING;
import static org.firstinspires.ftc.config.GardenConfig.SECOND_POSE_X;
import static org.firstinspires.ftc.config.GardenConfig.SECOND_POSE_Y;
import static org.firstinspires.ftc.config.TurretConfig.BlockerOpen;
import static org.firstinspires.ftc.config.TurretConfig.TurretGap;
import static org.firstinspires.ftc.config.TurretConfig.MaxBlockerWaitTime;
import static org.firstinspires.ftc.config.TurretConfig.TurretAutoFirstVelocity;

/*
 * Garden auto (see GardenAutoBase), then:
 *   14s     if the hive looked fine while shooting: drive to checkPose (heading 315) and
 *           look at the hive again; still standing -> park like SingleShot and stop here
 *   14s+    drive to the second pose
 *   18-25s  shoot again
 *   25s     park
 */
@Autonomous(name = "Twice_The_Fun", group = "OpMode")
public class Twice_The_Fun extends GardenAutoBase {
    // From GardenConfig (FTC Dashboard), read when INIT is pressed.
    private final Pose seccondPose = p.of(SECOND_POSE_X, SECOND_POSE_Y, SECOND_POSE_HEADING);

    // When the second shooting stage starts (ms after PLAY).
    private static final long SECOND_SHOOT_START_MS = 18_000;

    // Late hive check pose, from GardenConfig (FTC Dashboard), read when INIT is pressed.
    private final Pose checkPose = p.of(CHECK_POSE_X, CHECK_POSE_Y, CHECK_POSE_HEADING);

    private boolean boom = false;
    private boolean kaboom = false;

    // Late hive check state (only used when the hive looked fine while shooting).
    private boolean checkStarted = false;
    private boolean checkDone = false;
    private boolean atCheckPose = false;     // set when the drive to checkPose ends
    private long lookStartMs = -1;           // when we started looking at the hive
    private boolean hiveStanding = false;    // result of the check
    private final Set<Integer> checkTags = new HashSet<>();

    // From wherever the robot is now (garden or checkPose) to the second shooting pose.
    private Path toSecond() {
        Pose here = follower.pose();
        Pose from = p.of(here.x(), here.y(), Math.toDegrees(here.heading()));
        return line(from, seccondPose).linear(from, seccondPose);
    }

    private Path toCheckPose() {
        Pose here = follower.pose();
        Pose from = p.of(here.x(), here.y(), Math.toDegrees(here.heading()));
        return line(from, checkPose).linear(from, checkPose);
    }

    // Hive looked fine while shooting, but it may tip slowly: at 14s drive to checkPose,
    // look for hive tags, and decide whether it's still standing. Returns true once decided.
    private boolean runLateCheck(long elapsed) {
        if (!checkStarted) {
            if (elapsed <= 14_000) {
                return false;
            }
            checkStarted = true;
            phase = "late hive check: driving to look";
            switchTo(sequential(
                    race(follow(follower, toCheckPose()), waitMs(CHECK_DRIVE_MAX_MS)),
                    instant(() -> atCheckPose = true)));
            return false;
        }
        if (!atCheckPose) {
            return false;
        }
        if (lookStartMs < 0) {
            lookStartMs = elapsed;
            phase = "late hive check: looking";
        }
        checkTags.addAll(visibleHiveTags());
        telemetry.addData("Late check tags", checkTags);
        if (checkTags.size() >= CHECK_MIN_TAGS) {
            hiveStanding = true;
        } else if (elapsed - lookStartMs < CHECK_LOOK_MS) {
            return false;  // keep looking
        }
        checkDone = true;
        return true;
    }
    private Path park() {
        return line(seccondPose, park).linear(seccondPose, park);
    }

    @Override
    protected void afterGarden(long elapsed) {
        // Saw a hive tag 34-41 at the start and the hive didn't tip while shooting: at 14s
        // check it again from checkPose, since hives sometimes tip slowly.
        //   still standing -> park like SingleShot (around the middle garden)
        //   tipped late    -> second shot as below
        // Hive tipped while shooting, or no tag seen at all: second shot as below.
        if (tagSeenAndNoTip() && !checkDone) {
            if (!runLateCheck(elapsed)) {
                return;  // still driving to checkPose or looking
            }
        }
        if (checkDone && hiveStanding) {
            if (!kaboom) {
                kaboom = true;
                phase = "parking (hive still standing: " + checkTags + ")";
                switchTo(parkAroundGarden());
            }
            return;
        }
        if (!boom && elapsed > 14_000) {
            boom = true;
            phase = checkDone ? "hive tipped late, going to seccondPose" : "garden to seccondPose";
            launcher.setVelocity(TurretAutoFirstVelocity);
            switchTo(follow(follower, toSecond()));
        }
        if (elapsed > SECOND_SHOOT_START_MS && elapsed < 25_000) {
            launcher.setVelocity(TurretAutoFirstVelocity);
            boolean atSpeed = Math.abs(Math.abs(launcher.getVelocity()) - Math.abs(TurretAutoFirstVelocity))
                    <= Math.abs(TurretGap);
            // If the launcher still isn't at speed MaxBlockerWaitTime ms after this shooting
            // stage started (18s), shoot anyway.
            long msWaited = elapsed - SECOND_SHOOT_START_MS;
            boolean waitedLongEnough = msWaited >= MaxBlockerWaitTime;
            if (atSpeed || waitedLongEnough) {
                telemetry.addLine(atSpeed ? "Blocker Opening"
                        : "Blocker Opening (not at speed, waited " + msWaited + "ms)");
                blocker.setPosition(BlockerOpen);
                neoWindmill.setPower(1);
            }
        }
        if (!kaboom && elapsed > 25_000) {
            kaboom = true;
            blocker.setPosition(0);
            phase = "parking";
            switchTo(follow(follower, park()));
        }
    }
}
