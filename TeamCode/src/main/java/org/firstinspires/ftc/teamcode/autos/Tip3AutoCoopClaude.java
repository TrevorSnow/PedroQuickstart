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
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.FalconsTeleOpNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLimelight;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Auto flowchart:
 *
 * Go to shoot1, CHECK 0 (8 s)
 *   YES: shoot1, intake flower2, shoot flower2, intake flower1, go to shootFlower1, CHECK A1 (2 s)
 *          YES: shoot flower1, intake corner, shoot corner, park
 *          NO : shoot far side, intake corner, go to shootCorner, CHECK A2 (2 s)
 *                 YES: shoot corner, park
 *                 NO : park
 *   NO : shoot close side, intake flower1, go to far side, CHECK B1 (2 s)
 *          YES: shoot far side, intake flower2, shoot flower2, park
 *          NO : park
 *
 * CLOSE SIDE = shootCorner.  FAR SIDE = shootFlower2.  Change closeSide / farSide below if you want different spots.
 */
@Autonomous(name = "Tip3AutoCoopClaude", group = "Autonomous", preselectTeleOp = "FalconsTeleOp NT")
public class Tip3AutoCoopClaude extends LinearOpMode {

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

    // "close side" and "far side" from your flowchart
    private final Pose closeSide = poseFactory.of(36,24,235);
    private final Pose farSide = poseFactory.of(36,120,125);

    // intake poses
    private final Pose intakeFlower1 = poseFactory.of(46, 127, 90);
    private final Pose intakeFlower1Control1 = poseFactory.of(48.9755, 109.1379, 0);
    private final Pose intakeFlower2 = poseFactory.of(14, 45.4, 180);
    private final Pose intakeFlower2Control1 = poseFactory.of(20.789, 108.5054, 0);
    private final Pose intakeFlower2Control2 = poseFactory.of(33.7723, 44.9034, 0);
    private final Pose intakeFlower2Segment1Start = poseFactory.of(14, 45.4, 113);
    private final Pose intakeFlower2Segment1End = poseFactory.of(14, 45.4, 80);
    private final Pose intakeFlower2Segment3Start = poseFactory.of(14, 45.4, 82.2739);
    private final Pose intakeFlower2Segment3End = poseFactory.of(14, 45.4, 180);
    private final Pose intakeFlower2Segment4Heading = poseFactory.of(14, 45.4, 180);
    private final Pose intakeCorner = poseFactory.of(10.5207, 6.7939, 180);
    private final Pose intakeCornerControl1 = poseFactory.of(39.4947, 5.5479, 0);

    // flower 2 -> shootFlower2 curve
    private final Pose shootFlower2Control1 = poseFactory.of(28.0711, 19.166, 0);
    private final Pose shootFlower2Segment1Start = poseFactory.of(32.0468, 22.2395, 180);
    private final Pose shootFlower2Segment1End = poseFactory.of(32.0468, 22.2395, 230);

    // park
    private final Pose park = poseFactory.of(11.2858, 93.5557, -90);
    private final Pose parkControl1 = poseFactory.of(9.5154, 73.9236, 0);
    private final Pose parkSegment2Start = poseFactory.of(11.2858, 93.5557, -81.4322);
    private final Pose parkSegment2End = poseFactory.of(11.2858, 93.5557, 270);

    // STATE
    double launchVelocity = 2000;
    boolean hiveTipped = false, checkDone = false;

    // which check in the flowchart is pending
    static final int NONE = -1, C0 = 0, A1 = 1, A2 = 2, B1 = 3;
    int pending = C0;

    // intake sets
    static final int FLOWER2 = 0, FLOWER1 = 1, CORNER = 2;

    // ---------- PATH HELPERS ----------

    private Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    // Your tuned curves are used from the spot they were drawn for; anywhere else a straight line is used.
    private Path intakePath(int set, Pose from) {
        switch (set) {
            case FLOWER2:
                if (from == shoot1 || from == shootFlower1) {
                    return Paths.curve(from, intakeFlower2Control1, intakeFlower2Control2, intakeFlower2)
                            .heading(Interpolator.piecewise()
                                    .until(0.1009, Interpolator.linear(intakeFlower2Segment1Start, intakeFlower2Segment1End))
                                    .until(0.5877, Interpolator.tangent.reverse())
                                    .until(0.8272, Interpolator.linear(intakeFlower2Segment3Start, intakeFlower2Segment3End))
                                    .until(1, Interpolator.constant(intakeFlower2Segment4Heading)));
                }
                return line(from, intakeFlower2);
            case FLOWER1:
                if (from == shoot1) {
                    return Paths.curve(from, intakeFlower1Control1, intakeFlower1).constant(intakeFlower1);
                }
                return line(from, intakeFlower1);
            default:
                if (from == shootFlower2 || from == shootCorner) {
                    return Paths.curve(from, intakeCornerControl1, intakeCorner).constant(intakeCorner);
                }
                return line(from, intakeCorner);
        }
    }

    private Path toSpotPath(Pose from, Pose to) {
        if (from == intakeFlower2 && to == shootFlower2) {
            return Paths.curve(from, shootFlower2Control1, to)
                    .heading(Interpolator.piecewise()
                            .until(1, Interpolator.linear(shootFlower2Segment1Start, shootFlower2Segment1End)));
        }
        return line(from, to);
    }

    private Path parkFrom(Pose from) {
        if (from == shootCorner) {
            return Paths.curve(from, parkControl1, park)
                    .heading(Interpolator.piecewise()
                            .until(0.8199, Interpolator.tangent.reverse())
                            .until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
        }
        return Paths.line(from, park).heading(Interpolator.linear(from, park));
    }

    // ---------- COMMAND HELPERS ----------

    // Wait up to `seconds` for a tag, record the result, then signal the main loop
    private Command checkTip(double seconds) {
        return sequential(
                waitForTip(limelight, seconds),
                Command.build()
                        .setStart(() -> {
                            hiveTipped = limelight.isGood();
                            checkDone = true;
                        })
                        .setDone(() -> true));
    }

    // Drive to a shooting spot, spinning the launcher up on the way
    // (updateShooter turns the launcher off after each volley)
    private Command driveToSpot(Pose from, Pose to) {
        return follow(follower, toSpotPath(from, to).with(foresightConfig.maxPathSpeed.at(1.0)))
                .with(raiseLoader)
                .with(spinUpLauncher(launchVelocity));
    }

    private Command intakeCmd(int set, Pose from) {
        return follow(follower, intakePath(set, from).with(foresightConfig.maxPathSpeed.at(1.0)))
                .with(lowerLoader)
                .with(setIntakePower(1))
                .then(wait67(1.8));
    }

    // Park after shooting
    private Command parkCmd(Pose from) {
        return follow(follower, parkFrom(from));
    }

    // Park without shooting: stop the intake and launcher first
    private Command parkNoShotCmd(Pose from) {
        return sequential(
                setIntakePower(0),
                spinUpLauncher(0),
                follow(follower, parkFrom(from)));
    }

    // ---------- FLOWCHART ----------

    // Go to shoot1, then CHECK 0 (8 s)
    public Command startStage() {
        pending = C0;
        return sequential(
                follow(follower, shoot1()).with(spinUpLauncher(launchVelocity)),
                checkTip(8));
    }

    private Command afterCheck(int check) {
        switch (check) {

            case C0:
                if (hiveTipped) {
                    // YES: shoot 1, intake flower2, shoot flower2, intake flower1, go to shootFlower1, CHECK A1
                    pending = A1;
                    return sequential(
                            shootBalls(4),
                            intakeCmd(FLOWER2, shoot1),
                            driveToSpot(intakeFlower2, shootFlower2),
                            shootBalls(4),
                            intakeCmd(FLOWER1, shootFlower2),
                            driveToSpot(intakeFlower1, shootFlower1),
                            checkTip(2));
                } else {
                    // NO: shoot close side, intake flower1, go to far side, CHECK B1
                    pending = B1;
                    return sequential(
                            driveToSpot(shoot1, closeSide),         // close side is near shootCorner
                            shootBalls(4),
                            intakeCmd(FLOWER1, closeSide),
                            driveToSpot(intakeFlower1, farSide),
                            checkTip(2));
                }

            case A1:
                if (hiveTipped) {
                    // YES: shoot flower1, intake corner, shoot corner, park
                    pending = NONE;
                    return sequential(
                            shootBalls(4),
                            intakeCmd(CORNER, shootFlower1),
                            driveToSpot(intakeCorner, shootCorner),
                            shootBalls(4),
                            parkCmd(shootCorner));
                } else {
                    // NO: shoot far side, intake corner, go to shootCorner, CHECK A2
                    pending = A2;
                    return sequential(
                            driveToSpot(shootFlower1, farSide),
                            shootBalls(4),
                            intakeCmd(CORNER, farSide),
                            driveToSpot(intakeCorner, shootCorner),
                            checkTip(2));
                }

            case A2:
                pending = NONE;
                return hiveTipped
                        ? sequential(shootBalls(4), parkCmd(shootCorner))   // YES: shoot corner, park
                        : parkNoShotCmd(shootCorner);                       // NO: park

            case B1:
            default:
                pending = NONE;
                if (hiveTipped) {
                    // YES: shoot far side, intake flower2, shoot flower2, park
                    return sequential(
                            shootBalls(4),
                            intakeCmd(FLOWER2, farSide),
                            driveToSpot(intakeFlower2, shootFlower2),
                            shootBalls(4),
                            parkCmd(shootFlower2));
                } else {
                    // NO: park
                    return parkNoShotCmd(farSide);
                }
        }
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

            if (checkDone && pending != NONE) {
                checkDone = false;
                schedule(afterCheck(pending));        // sets `pending` to the next check (or NONE)
            }

            telemetry.addData("Pending check", pending);
            telemetry.addData("Hive tipped", hiveTipped);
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