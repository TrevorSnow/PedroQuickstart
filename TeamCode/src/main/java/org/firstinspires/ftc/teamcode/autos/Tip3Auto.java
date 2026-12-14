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
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.FalconsTeleOpNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Tip2Auto", group = "Autonomous", preselectTeleOp = "FalconsTeleOpNoTurret")
public class Tip3Auto extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    boolean red = true;

    // POSES
    private final Pose start = poseFactory.of(40.0282, 8.9983, 270);
    private final Pose shoot1 = poseFactory.of(42.8657, 16.0952, 250);
    private final Pose intakeFlower2 = poseFactory.of(14, 45.4, 180);
    private final Pose intakeFlower2Control1 = poseFactory.of(32.014, 45.1247, 0);
    private final Pose intakeFlower2Segment1Start = poseFactory.of(14, 45.4, 250);
    private final Pose intakeFlower2Segment1End = poseFactory.of(14, 45.4, 180);
    private final Pose intakeFlower2Segment2Heading = poseFactory.of(14, 45.4, 180);
    private final Pose shootFlower2 = poseFactory.of(49.6157, 120.2663, 106);
    private final Pose shootFlower2Control1 = poseFactory.of(41.8468, 50.5107, 0);
    private final Pose shootFlower2Control2 = poseFactory.of(5.5297, 96.9724, 0);
    private final Pose shootFlower2Segment1Start = poseFactory.of(49.6157, 120.2663, 180);
    private final Pose shootFlower2Segment1End = poseFactory.of(49.6157, 120.2663, 90);
    private final Pose shootFlower2Segment3Start = poseFactory.of(49.6157, 120.2663, 70);
    private final Pose shootFlower2Segment3End = poseFactory.of(49.6157, 120.2663, 106);
    private final Pose intakeFlower1 = poseFactory.of(46, 127, 90);
    private final Pose shootFlower1Start = poseFactory.of(46, 127, 90);
    private final Pose shootFlower1 = poseFactory.of(43.8436, 120.3326, 113);
    private final Pose intakePreload = poseFactory.of(10.1816, 73.7967, 180);
    private final Pose intakePreloadControl1 = poseFactory.of(24.7036, 71.0837, 0);
    private final Pose intakePreloadSegment1Start = poseFactory.of(10.1816, 73.7967, 113);
    private final Pose intakePreloadSegment1End = poseFactory.of(10.1816, 73.7967, 180);
    private final Pose intakePreloadSegment2Heading = poseFactory.of(10.1816, 73.7967, 180);
    private final Pose shootPreloadStart = poseFactory.of(10.1816, 73.7967, 180);
    private final Pose shootPreload = poseFactory.of(29.1641, 21.3813, 235);
    private final Pose intakeCorner = poseFactory.of(11.8946, 7.2936, 180);
    private final Pose intakeCornerControl1 = poseFactory.of(32.4134, 3.9978, 0);
    private final Pose shootCornerStart = poseFactory.of(11.8946, 7.2936, 180);
    private final Pose shootCorner = poseFactory.of(26.2324, 18.6834, 235);
    private final Pose park = poseFactory.of(11.4855, 93.955, -78.9152);

    // Autonomous routine

    double launchVelocity = 2000;
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot1())
                        .with(spinUpLauncher(launchVelocity))
                        .then(wait67(0.1)),
                shootBalls(4),

                follow(follower, intakeFlower2().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(lowerLoader)
                        .with(setIntakePower(1))
                        .then(wait67(2)),
                follow(follower, shootFlower2().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(spinUpLauncher(launchVelocity)),
                shootBalls(4),

                follow(follower, intakeFlower1().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(setIntakePower(1))
                        .then(wait67(2)),
                follow(follower, shootFlower1().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(raiseLoader)
                        .with(spinUpLauncher(launchVelocity)),
                shootBalls(4),

                follow(follower, intakePreload().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(setIntakePower(1))
                        .then(wait67(2)),
                follow(follower, shootPreload().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(spinUpLauncher(launchVelocity)),
                shootBalls(4),

                follow(follower, intakeCorner().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(setIntakePower(1))
                        .then(wait67(2)),
                follow(follower, shootCorner().with(foresightConfig.maxPathSpeed.at(1.0)))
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
        return Paths.curve(shoot1, intakeFlower2Control1, intakeFlower2).heading(Interpolator.piecewise().until(0.3971, Interpolator.linear(intakeFlower2Segment1Start, intakeFlower2Segment1End)).until(1, Interpolator.constant(intakeFlower2Segment2Heading)));
    }

    public Path shootFlower2() {
        return Paths.curve(intakeFlower2, shootFlower2Control1, shootFlower2Control2, shootFlower2).heading(Interpolator.piecewise().until(0.2226, Interpolator.linear(shootFlower2Segment1Start, shootFlower2Segment1End)).until(0.6389, Interpolator.tangent).until(1, Interpolator.linear(shootFlower2Segment3Start, shootFlower2Segment3End)));
    }

    public Path intakeFlower1() {
        return Paths.line(shootFlower2, intakeFlower1).constant(intakeFlower1);
    }

    public Path shootFlower1() {
        return Paths.line(shootFlower1Start, shootFlower1).linear(shootFlower1Start, shootFlower1);
    }

    public Path intakePreload() {
        return Paths.curve(shootFlower1, intakePreloadControl1, intakePreload).heading(Interpolator.piecewise().until(0.7718, Interpolator.linear(intakePreloadSegment1Start, intakePreloadSegment1End)).until(1, Interpolator.constant(intakePreloadSegment2Heading)));
    }

    public Path shootPreload() {
        return Paths.line(shootPreloadStart, shootPreload).linear(shootPreloadStart, shootPreload);
    }

    public Path intakeCorner() {
        return Paths.curve(shootPreload, intakeCornerControl1, intakeCorner).constant(intakeCorner);
    }

    public Path shootCorner() {
        return Paths.line(shootCornerStart, shootCorner).linear(shootCornerStart, shootCorner);
    }

    public Path park() {
        return Paths.line(shootCorner, park).reverseTangent();
    }
}
