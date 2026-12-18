package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.lowerLoader;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.raiseLoader;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.robotPose;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setIntakePower;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setLauncher;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setLightColor;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.shootBalls;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.spinUpLauncher;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.wait67;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.waitForTip;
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
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.FalconsTeleOpNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLimelight;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Tip3AutoCoop", group = "Autonomous", preselectTeleOp = "FalconsTeleOp NT")
public class Tip3AutoCoop extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    KestrelLimelight limelight = new KestrelLimelight();

    boolean red = true;

    // POSES
    private final Pose start = poseFactory.of(58.9947, 132.3803, 90);
    private final Pose shoot1 = poseFactory.of(58.8375, 128, 90);
    private final Pose intakeFlower1 = poseFactory.of(46, 129, 90);
    private final Pose intakeFlower1Control1 = poseFactory.of(48.9755, 109.1379, 0);
    private final Pose shootFlower1Start = poseFactory.of(46, 129, 90);
    private final Pose shootFlower1 = poseFactory.of(45.4408, 125.3379, 113);
    private final Pose intakeFlower2 = poseFactory.of(13.2, 48, 180);
    private final Pose intakeFlower2Control1 = poseFactory.of(20.789, 108.5054, 0);
    private final Pose intakeFlower2Control2 = poseFactory.of(33.7723, 44.9034, 0);
    private final Pose intakeFlower2Segment1Start = poseFactory.of(14, 45.4, 113);
    private final Pose intakeFlower2Segment1End = poseFactory.of(14, 45.4, 80);
    private final Pose intakeFlower2Segment3Start = poseFactory.of(14, 45.4, 82.2739);
    private final Pose intakeFlower2Segment3End = poseFactory.of(14, 45.4, 180);
    private final Pose intakeFlower2Segment4Heading = poseFactory.of(14, 45.4, 180);
    private final Pose shootFlower2 = poseFactory.of(32.0468, 20.2395, 232);
    private final Pose shootFlower2Control1 = poseFactory.of(28.0711, 19.166, 0);
    private final Pose shootFlower2Segment1Start = poseFactory.of(32.0468, 22.2395, 180);
    private final Pose shootFlower2Segment1End = poseFactory.of(32.0468, 22.2395, 230);
    private final Pose intakeCorner = poseFactory.of(13.1207, 7.2939, 180);
    private final Pose intakeCornerControl1 = poseFactory.of(33.4947, 5.5479, 0);
    private final Pose shootCornerStart = poseFactory.of(12.8207, 6.7939, 180);
    private final Pose shootCorner = poseFactory.of(29.6892, 22.0307, 230);
    private final Pose park = poseFactory.of(11.2858, 93.5557, -90);
    private final Pose parkControl1 = poseFactory.of(9.5154, 73.9236, 0);
    private final Pose parkSegment2Start = poseFactory.of(11.2858, 93.5557, -81.4322);
    private final Pose parkSegment2End = poseFactory.of(11.2858, 93.5557, 270);

    // Autonomous routine

    double launchVelocity = 2000;
    boolean phase1Done = false, phase2Scheduled = false, hiveTipped = false;

    private final Command decide = Command.build()
            .setStart(() -> {
                hiveTipped = limelight.isGood();
                phase1Done = true;
            })
            .setDone(() -> true);

    public Command autoRoutineStart() {
        return follow(follower, shoot1())
                .with(spinUpLauncher(launchVelocity))
                .then(waitForTip(limelight, 12))
                .then(setLightColor(0.49))
                .then(wait67(1))
                .then(decide);
    }


    public Command autoRoutineHiveTipped() {
        return sequential(
                shootBalls(4)
                        .with(lowerLoader),

                follow(follower, intakeFlower1().with(foresightConfig.maxPathSpeed.at(1.0)).with(foresightConfig.parametricTConstraint.at(0.1)))
                        .with(setIntakePower(1))
                        .then(wait67(1.8)),
                follow(follower, shootFlower1().with(foresightConfig.maxPathSpeed.at(1.0)).with(foresightConfig.parametricTConstraint.at(0.025)))
                        .with(spinUpLauncher(launchVelocity)),
                        //.with(raiseLoader),
                shootBalls(4),

                follow(follower, intakeFlower2().with(foresightConfig.maxPathSpeed.at(1.0)))
                        //.with(waitUntil(() -> follower.parametricCompletion() > 0.6))
                        //.with(lowerLoader)
                        .with(setIntakePower(1))
                        .then(wait67(1.8)),
                follow(follower, shootFlower2().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(raiseLoader)
                        .with(spinUpLauncher(launchVelocity)),
                shootBalls(4),

                follow(follower, intakeCorner().with(foresightConfig.maxPathSpeed.at(0.5)))
                        .with(lowerLoader)
                        .with(setIntakePower(1))
                        .then(wait67(1.8)),
                follow(follower, shootCorner().with(foresightConfig.maxPathSpeed.at(1.0)))
                        .with(raiseLoader)
                        .with(spinUpLauncher(launchVelocity)),
                shootBalls(4),

                follow(follower, park())
        );
    }

    public Command autoRoutineNoTip() {
        return follow(follower, parkFail())
                .with(raiseLoader)
                .with(spinUpLauncher(0))
                .with(setLightColor(0.28))
                ;
    }

    @Override
    public void runOpMode() {
        KestrelLauncherNoTurret launcher = new KestrelLauncherNoTurret();
        launcher.init(hardwareMap);
        limelight.init(hardwareMap);
        limelight.switchPipeline(2);
        red = true;
        limelight.start();

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) {
                red = false;
                limelight.switchPipeline(1);
            } else if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) {
                red = true;
                limelight.switchPipeline(2);
            }
            limelight.update();
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            limelight.addTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) return;
        schedule(autoRoutineStart());

        while (opModeIsActive()) {
            robotPose = follower.pose();
            follower.update();
            Scheduler.execute();
            launcher.setTarget(red);
            launcher.update();
            launcher.updateShooter(launchVelocity);
            limelight.update();
            limelight.addTelemetry(telemetry);

            FalconsTeleOpNoTurret.stephenPose = follower.pose();

            if (phase1Done && !phase2Scheduled) {
                phase2Scheduled = true;
                schedule(hiveTipped ? autoRoutineHiveTipped() : autoRoutineNoTip());
            }

            telemetry.addData("isgood", limelight.isGood());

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

    public Path intakeFlower1() {
        return Paths.curve(shoot1, intakeFlower1Control1, intakeFlower1).constant(intakeFlower1);
    }

    public Path shootFlower1() {
        return Paths.line(shootFlower1Start, shootFlower1).linear(shootFlower1Start, shootFlower1);
    }

    public Path intakeFlower2() {
        return Paths.curve(shootFlower1, intakeFlower2Control1, intakeFlower2Control2, intakeFlower2).linear(shootFlower1,intakeFlower2);//.heading(Interpolator.piecewise().until(0.1009, Interpolator.linear(intakeFlower2Segment1Start, intakeFlower2Segment1End)).until(0.5877, Interpolator.tangent.reverse()).until(0.8272, Interpolator.linear(intakeFlower2Segment3Start, intakeFlower2Segment3End)).until(1, Interpolator.constant(intakeFlower2Segment4Heading)));
    }

    public Path shootFlower2() {
        return Paths.curve(intakeFlower2, shootFlower2Control1, shootFlower2).linear(intakeFlower2,shootFlower2);//.heading(Interpolator.piecewise().until(1, Interpolator.linear(shootFlower2Segment1Start, shootFlower2Segment1End)));
    }

    public Path intakeCorner() {
        return Paths.curve(shootFlower2, intakeCornerControl1, intakeCorner).constant(intakeCorner);
    }

    public Path shootCorner() {
        return Paths.line(shootCornerStart, shootCorner).linear(shootCornerStart, shootCorner);
    }

    public Path park() {
        return Paths.curve(shootCorner, parkControl1, park).linear(shootCorner,park);//.heading(Interpolator.piecewise().until(0.8199, Interpolator.tangent.reverse()).until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }

    public Path parkFail() {
        return Paths.line(shoot1, park).heading(Interpolator.linear(shoot1, park));
    }
}
