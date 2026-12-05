package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.config.LauncherConfig.autoLauncherGap;
import static org.firstinspires.ftc.config.LauncherConfig.autoLauncherTargetVelocity;
import static org.firstinspires.ftc.config.TurretConfig.BlockerOpen;

/*
 * Garden auto (see GardenAutoBase), then:
 *   14s     drive from the garden to the second pose
 *   18-26s  shoot again
 *   26s     park
 */
@Autonomous(name = "Twice_The_Fun", group = "OpMode")
public class Twice_The_Fun extends GardenAutoBase {
    private final Pose seccondPose = p.of(32,34,230);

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
        if (elapsed > 18_000 && elapsed < 25_000) {
            launcher.setVelocity(autoLauncherTargetVelocity());
            boolean atSpeed = Math.abs(Math.abs(launcher.getVelocity()) - Math.abs(autoLauncherTargetVelocity()))
                    <= Math.abs(autoLauncherGap);
            if (atSpeed) {
                telemetry.addLine("Blocker Opening");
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
