package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.config.LauncherConfig.autoLauncherTargetVelocity;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Garden auto (see GardenAutoBase), then:
 *   14s     drive from the garden to the second pose
 *   18-26s  shoot again
 *   26s     park
 */
@Autonomous(name = "Twice_The_Fun", group = "OpMode")
public class AutoShootGarden extends GardenAutoBase {
    private final Pose seccondPose = p.of(32, 34, 216);

    private boolean boom = false;
    private boolean kaboom = false;

    private Path GardenToSecond() {
        return line(gardenPose, seccondPose).linear(gardenPose, seccondPose);
    }

    private Path park() {
        return line(seccondPose, park).linear(seccondPose, park);
    }

    @Override
    protected void afterGarden(long elapsed) {
        if (!boom && elapsed > 14_000) {
            boom = true;
            phase = "garden to seccondPose";
            launcher.setVelocity(autoLauncherTargetVelocity());
            switchTo(follow(follower, GardenToSecond()));
        }
        if (elapsed > 18_000 && elapsed < 26_000) {
            launcher.setVelocity(autoLauncherTargetVelocity());
            blocker.setPosition(0.3);
            neoWindmill.setPower(1);
            intakePower += 0.5;
        }
        if (!kaboom && elapsed > 26_000) {
            kaboom = true;
            blocker.setPosition(0);
            phase = "parking";
            switchTo(follow(follower, park()));
        }
    }
}
