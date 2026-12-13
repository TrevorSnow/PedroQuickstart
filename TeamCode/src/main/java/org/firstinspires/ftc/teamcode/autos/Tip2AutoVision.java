package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.lowerLoader;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.raiseLoader;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.robotPose;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setIntakePower;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.shootBalls;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.spinUpLauncher;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.wait67;
import static org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.FalconsTeleOpNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Tip2AutoVision", group = "Autonomous", preselectTeleOp = "FalconsTeleOpNoTurret")
public class Tip2AutoVision extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    boolean red = true;

    // POSES
    private final Pose start = poseFactory.of(38.431, 8.3993, 270);
    private final Pose shoot1 = poseFactory.of(42.8657, 16.0952, 255);
    private final Pose intakeFlower2Start = shoot1;
    private final Pose intakeFlower2 = poseFactory.of(16.5, 45.4, 180);
    private final Pose intakeFlower2Control1 = poseFactory.of(25.8249, 50.1159, 0);
    private final Pose shootFlower2Start = intakeFlower2;
    private final Pose shootFlower2 = poseFactory.of(50.2147, 120.2663, 104);
    private final Pose shootFlower2Control1 = poseFactory.of(41.8468, 50.5107, 0);
    private final Pose shootFlower2Control2 = poseFactory.of(18.3071, 106.7551, 0);
    private final Pose intakeFlower1Start = shootFlower2;
    private final Pose intakeFlower1 = poseFactory.of(51.0709, 127, 90);
    private final Pose shootFlower1Start = intakeFlower1;
    private final Pose shootFlower1 = poseFactory.of(43.8436, 120.3326, 113);
    private final Pose parkStart = shootFlower1;
    private final Pose park = poseFactory.of(14, 120.3085, 90);

    // Autonomous routine

    double launchVelocity = 2000;
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot1())
                        .with(spinUpLauncher(launchVelocity))
                        .then(wait67(0.1)),
                shootBalls(4),

                //follow(follower, park2())

                follow(follower, intakeFlower2().with(foresightConfig.maxPathSpeed.at(0.8)))
                        .with(lowerLoader)
                        .with(setIntakePower(1))
                        .then(wait67(2)),
                follow(follower, shootFlower2().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(spinUpLauncher(launchVelocity)),
                shootBalls(4),

                follow(follower, intakeFlower1().with(foresightConfig.maxPathSpeed.at(0.5)))
                        .with(setIntakePower(1))
                        .then(wait67(2)),
                follow(follower, shootFlower1().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(raiseLoader)
                        .with(spinUpLauncher(launchVelocity)),
                shootBalls(4),

                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        KestrelLauncherNoTurret launcher = new KestrelLauncherNoTurret();
        launcher.init(hardwareMap);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            robotPose = follower.pose();
            follower.update();
            Scheduler.execute();
            launcher.setTarget(red);
            launcher.update();
            launcher.updateShooter(launchVelocity);
            FalconsTeleOpNoTurret.stephenPose = follower.pose();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.addLine();
            KestrelLauncherNoTurret.addTelemetry(telemetry);

            telemetry.update();
        }
    }

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path intakeFlower2() {
        return Paths.curve(intakeFlower2Start, intakeFlower2Control1, intakeFlower2).linear(intakeFlower2Start, intakeFlower2);
    }

    public Path shootFlower2() {
        return Paths.curve(shootFlower2Start, shootFlower2Control1, shootFlower2Control2, shootFlower2).linear(shootFlower2Start, shootFlower2);
    }

    public Path intakeFlower1() {
        return Paths.line(intakeFlower1Start, intakeFlower1).linear(intakeFlower1Start, intakeFlower1);
    }

    public Path shootFlower1() {
        return Paths.line(shootFlower1Start, shootFlower1).linear(shootFlower1Start, shootFlower1);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
