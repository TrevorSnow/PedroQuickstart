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

import java.util.function.Supplier;

/**
 * Simple cycle auto. The robot holds 4 balls max and every volley fires all 4.
 *
 * Sides:  TOP    = shoot1, shootFlower1
 *         BOTTOM = shootFlower2, shootCorner
 *
 * 1. Drive to shoot1 and wait up to 8 s for the partner to tip the hive.
 *      open  -> shoot the preload at shoot1, next volley goes to the BOTTOM side
 *      shut  -> drive to the BOTTOM side and shoot there (tips the hive), next volley goes to the TOP side
 * 2. For each intake set (flower 2, flower 1, corner):
 *      intake, drive to the spot on the wanted side, wait up to 2 s for it to be open
 *      open  -> shoot, next volley goes to the other side
 *      shut  -> drive to the other side and shoot there, next volley goes back to the wanted side
 * 3. Park.
 */
@Autonomous(name = "Tip3AutoCoopClaude2", group = "Autonomous", preselectTeleOp = "FalconsTeleOp NT")
public class Tip3AutoCoopClaude2 extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    KestrelLimelight limelight = new KestrelLimelight();

    boolean red = true;

    // POSES
    private final Pose start = poseFactory.of(58.9947, 132.3803, 90);

    // shooting spots
    private final Pose shoot1 = poseFactory.of(58.8375, 128, 90);
    private final Pose shootFlower1 = poseFactory.of(45.4408, 117.3379, 113);
    private final Pose shootFlower2 = poseFactory.of(32.0468, 22.2395, 230);
    private final Pose shootCorner = poseFactory.of(29.6892, 22.0307, 230);

    // intake poses, in the order they are collected
    private final Pose[] intakePoses = {
            poseFactory.of(14, 45.4, 180),          // flower 2
            poseFactory.of(46, 127, 90),            // flower 1
            poseFactory.of(10.5207, 6.7939, 180)    // corner
    };

    private final Pose park = poseFactory.of(11.2858, 93.5557, 270);

    // STATE
    double launchVelocity = 2000;
    Pose here = shoot1;                       // where the robot will be once the commands built so far finish
    Command nextCommand = null;               // chosen branch, scheduled from the main loop

    // ---------- HELPERS ----------

    private Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    // Drive to intake set i, run the intake, wait for the balls
    private Command intake(int i) {
        Pose to = intakePoses[i];
        Command c = follow(follower, line(here, to).with(foresightConfig.maxPathSpeed.at(0.6)))
                .with(lowerLoader)
                .with(setIntakePower(1))
                .then(wait67(1.8));
        here = to;
        return c;
    }

    // Drive to a shooting spot, spinning the launcher up on the way
    // (updateShooter turns the launcher off after each volley)
    private Command goTo(Pose to) {
        if (here == to) return wait67(0);
        Command c = follow(follower, line(here, to).with(foresightConfig.maxPathSpeed.at(1.0)))
                .with(raiseLoader)
                .with(spinUpLauncher(launchVelocity));
        here = to;
        return c;
    }

    // Spot to shoot from on a given side for intake set i
    private Pose spot(boolean top, int i) {
        if (top) return shootFlower1;
        return (i == 2) ? shootCorner : shootFlower2;
    }

    // Wait up to `seconds` for the hive to be open, then pick a branch.
    // Only the chosen supplier runs, so `here` only changes for the branch that is taken.
    private Command check(double seconds, Supplier<Command> open, Supplier<Command> shut) {
        return sequential(
                waitForTip(limelight, seconds),
                Command.build()
                        .setStart(() -> nextCommand = limelight.isGood() ? open.get() : shut.get())
                        .setDone(() -> true));
    }

    // ---------- THE AUTO ----------

    // One cycle: intake set i, go to the wanted side, check, shoot (or shoot the other side), next cycle
    private Command cycle(int i, boolean wantTop) {
        if (i >= intakePoses.length) {
            return follow(follower, line(here, park));
        }
        Pose target = spot(wantTop, i);
        Command driveAndIntake = sequential(intake(i), goTo(target));
        return sequential(
                driveAndIntake,
                check(2,
                        // open: shoot here, next volley on the other side
                        () -> sequential(shootBalls(4), cycle(i + 1, !wantTop)),
                        // shut: shoot the other side instead, next volley back on the wanted side
                        () -> {
                            Pose other = spot(!wantTop, i);
                            return sequential(goTo(other), shootBalls(4), cycle(i + 1, wantTop));
                        }));
    }

    // Drive to shoot1 and wait up to 8 s for the partner's tip
    public Command startStage() {
        here = shoot1;
        return sequential(
                follow(follower, shoot1()).with(spinUpLauncher(launchVelocity)),
                check(8,
                        () -> sequential(shootBalls(4), cycle(0, false)),
                        () -> sequential(goTo(shootFlower2), shootBalls(4), cycle(0, true))));
    }

    // ---------- OPMODE ----------

    @Override
    public void runOpMode() {
        KestrelLauncherNoTurret launcher = new KestrelLauncherNoTurret();
        launcher.init(hardwareMap);
        limelight.init(hardwareMap);
        limelight.switchPipeline(red ? 2 : 1);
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
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        schedule(startStage());

        while (opModeIsActive()) {
            robotPose = follower.pose();
            follower.update();
            Scheduler.execute();
            launcher.setTarget(red);
            launcher.update();
            launcher.updateShooter(launchVelocity);   // required, or shootBalls never shoots
            limelight.update();
            FalconsTeleOpNoTurret.stephenPose = follower.pose();

            // Schedule the branch chosen by the last check (done here, not inside a command)
            if (nextCommand != null) {
                Command c = nextCommand;
                nextCommand = null;
                schedule(c);
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.addLine();
            limelight.addTelemetry(telemetry);
            KestrelLauncherNoTurret.addTelemetry(telemetry);
            telemetry.update();
        }

        limelight.stop();
    }

    // ---------- FIRST PATH ----------

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }
}