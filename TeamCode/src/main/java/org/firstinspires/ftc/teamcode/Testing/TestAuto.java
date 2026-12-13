package org.firstinspires.ftc.teamcode.Testing;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.lowerLoader;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.raiseLoader;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.robotPose;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setIntakePower;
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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.FalconsTeleOpNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLimelight;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "TestAuto", group = "Autonomous", preselectTeleOp = "FalconsTeleOpNoTurret")
public class TestAuto extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    boolean red = true;
    KestrelLimelight limelight = new KestrelLimelight();


    // POSES
    private final Pose start = poseFactory.of(12, 12, 270);
    private final Pose park = poseFactory.of(12, 24, 270);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                //shootBalls(4),
                setIntakePower(1),
                waitForTip(limelight, 30),
                setIntakePower(0)
                //follow(follower, park())
        );
    }



    @Override
    public void runOpMode() {
        KestrelLauncherNoTurret launcher = new KestrelLauncherNoTurret();
        launcher.init(hardwareMap);
        limelight.init(hardwareMap);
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
        schedule(autoRoutine());

        while (opModeIsActive()) {
            robotPose = follower.pose();
            follower.update();
            Scheduler.execute();
            launcher.setTarget(red);
            launcher.update();
            limelight.update();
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

    public Path park() {
        return Paths.line(start, park).linear(start, park);
    }
}
