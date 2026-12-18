package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.mechanisms.Flower.findClosest;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.determineRotationDirection;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.getIntakeCurrent;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.headingError;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setGate;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setIntake;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setLauncher;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setLight;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setLoader;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.targetVelocity;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.Flower;
import org.firstinspires.ftc.teamcode.mechanisms.HeadingPIDF;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLimelight;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Arrays;
import java.util.List;

@Config
@TeleOp (name = "FalconsTeleOp NT")
public class FalconsTeleOpNoTurret extends OpMode {
    Follower follower;
    KestrelLauncherNoTurret launcher;
    HeadingPIDF headingPIDF;
    KestrelLimelight limelight;
    ElapsedTime highCurrentTimer = new ElapsedTime();
    public static boolean red, driveOnHold = false;
    public static double
            heading_p = 0.0130, heading_i = 0.00, heading_d = 0.00153, heading_f = 0.06,
            closeVelocity = 2000, farVelocity = 2400;
    public static Pose stephenPose = new Pose(38.431, 8.3993, Math.toRadians(270)), resetPoseR = new Pose(8.01, 9.64, Math.toRadians(270)), resetPoseL = new Pose(8.01, 132.33, Math.toRadians(90));
    //double[] stepSizes = {1.0, 0.1, 0.01, 0.001, 0.0001};
    //int stepIndex;
    double angularVelocity = 0;
    boolean lastRB = false, imSoFull = false;

    ElapsedTime rbTimer = new ElapsedTime();
    static final double DOUBLE_CLICK_MS = 300;

    static final int POLLEN = 0, BLUETAGS = 1, REDTAGS = 2, LOCALIZATION = 3;

    FtcDashboard dashboard = FtcDashboard.getInstance();
    Telemetry dashboardTelemetry = dashboard.getTelemetry();


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launcher = new KestrelLauncherNoTurret();
        limelight = new KestrelLimelight();
        limelight.init(hardwareMap, 1);

        headingPIDF = new HeadingPIDF(0,0,0,0);
        headingPIDF.reset();
        launcher.init(hardwareMap);
        setLoader(false);
        follower.setPose(stephenPose);
    }

    @Override
    public void start() {
        limelight.switchPipeline(BLUETAGS);
        limelight.start();
    }

    @Override
    public void loop() {
        // INIT
            stephenPose = follower.pose();
            KestrelLauncherNoTurret.robotPose = stephenPose;
            launcher.update();
            limelight.update();
            headingPIDF.setCoefficients(new PIDFCoefficients(heading_p, heading_i, heading_d, heading_f));
            if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) {
               follower.setPose(resetPoseL);
            }
            if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) {
                follower.setPose(resetPoseR);
            }

            /*if (gamepad1.yWasPressed()) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            if (gamepad1.dpadUpWasPressed()) {
                heading_i += stepSizes[stepIndex];
                //KestrelLauncherNoTurret.launcher_f += stepSizes[stepIndex];
            }
            if (gamepad1.dpadDownWasPressed()) {
                heading_i -= stepSizes[stepIndex];
                //KestrelLauncherNoTurret.launcher_f -= stepSizes[stepIndex];
            }
            if (gamepad1.dpadRightWasPressed()) {
                heading_d += stepSizes[stepIndex];
                //KestrelLauncherNoTurret.launcher_p += stepSizes[stepIndex];
            }
            if (gamepad1.dpadLeftWasPressed()) {
                heading_d -= stepSizes[stepIndex];
                //KestrelLauncherNoTurret.launcher_p -= stepSizes[stepIndex];
            }*/

            List<Flower> flowers = Arrays.asList(
                    new Flower(1, 144, 96),
                    new Flower(2, 48, 144),
                    new Flower(3, 0, 48),
                    new Flower(4, 96, 0));
            Flower targetF = findClosest(flowers, stephenPose);


        // DRIVING
            if (gamepad1.left_trigger_pressed){
                //if (!limelight.isGood())
                    angularVelocity = headingPIDF.calculate(headingError);
                //else angularVelocity = headingPIDF.calculate(-limelight.getTx()); // TODO Add offset
            } else if (gamepad1.x) {
                angularVelocity = headingPIDF.calculate(determineRotationDirection(Math.toDegrees(stephenPose.heading()), targetF.id * 90.0-90));
            } else {
                angularVelocity = -gamepad1.right_stick_x;
            }
            if (gamepad1.leftTriggerWasReleased() || gamepad1.xWasReleased()) {
                headingPIDF.reset();
            }

            driveOnHold = gamepad1.dpadUpWasPressed() != driveOnHold;

            if (driveOnHold) {
                ManualDrive.driveOrHold(
                        follower,
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        angularVelocity
                );
            } else {
                follower.manual(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        angularVelocity
                );}

            stephenPose = follower.pose();
            KestrelLauncherNoTurret.robotPose = stephenPose;


        // LAUNCHER STUFF
            //red = (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) != red;
            // isShooting = (gamepad1.yWasPressed() || gamepad2.yWasPressed()) != isShooting;


        // INTAKE
            setGate(gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed || gamepad2.right_bumper);

            if (getIntakeCurrent() <= 8.1) highCurrentTimer.reset();
            if (highCurrentTimer.milliseconds() > 150) imSoFull = true;

            double intakePower;
            if (gamepad1.right_bumper || gamepad2.right_bumper) {
                if ((gamepad1.a || gamepad1.b || gamepad2.a || gamepad2.b) && (gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed)) {
                    intakePower = Math.abs(headingError) < 2 ? 0.9 : 0;
                } else {
                    intakePower = 1;
                }
            } else if (gamepad1.left_bumper || gamepad2.left_bumper) {
                intakePower = -1;
            } else {
                intakePower = 0;
            }

            if (gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed || gamepad2.right_bumper || intakePower < 0) imSoFull = false;
            boolean rb = gamepad1.right_bumper;
            if (rb && !lastRB) {                                  // new press
                if (rbTimer.milliseconds() < DOUBLE_CLICK_MS) {   // second press within window
                    imSoFull = false;
                    highCurrentTimer.reset();                     // prevents instant re-latch
                }
                rbTimer.reset();
            }
            lastRB = rb;

            if (imSoFull) {
                if (intakePower > 0) {intakePower = 0;}
                setLight(0.28);
            } else {
                setLight(0.26);
            }
            setIntake(intakePower);



        // LAUNCHER
            launcher.setTarget(red);

            double add;
            double launchVelocity;

            if (gamepad1.a || gamepad2.a) {
                add = gamepad2.right_bumper ? 130 : 0;
                launchVelocity = closeVelocity + add;
            } else if (gamepad1.b || gamepad2.b) {
                launchVelocity = farVelocity;
            } else if (gamepad1.y || gamepad2.y) {
                launchVelocity = -1000;
            } else if (gamepad2.x) {
                launchVelocity = targetVelocity;
            } else {
                launchVelocity = 0;
            }setLauncher(launchVelocity);

        // LOADER
            setLoader(gamepad1.x || gamepad2.x);

        // TELEMETRY
            telemetry.addData("X", stephenPose.x());
            telemetry.addData("Y", stephenPose.y());
            telemetry.addData("Heading", Math.toDegrees(stephenPose.heading()));
            telemetry.addData("hError", headingError);
            telemetry.addData("flower id", targetF.id);
            telemetry.addData("flowerHeading", targetF.id * 90);
            telemetry.addData("flowerRotation", determineRotationDirection(Math.toDegrees(stephenPose.heading()), targetF.id * 90.0-90));
            telemetry.addLine();
            //telemetry.addData("stepSize", "%.4f (X/Y)", stepSizes[stepIndex]);
            /*telemetry.addData("P", "%.4f (Dpad U/D)", KestrelLauncherNoTurret.launcher_p);
            telemetry.addData("F","%.4f (Dpad L/R)", KestrelLauncherNoTurret.launcher_f);
            telemetry.addData("P", "%.4f (Dpad U/D)", heading_p);
            telemetry.addData("D", "%.4f (Dpad L/R)", heading_d);*/
            //telemetry.addData("i", "%.4f (Dpad U/D)", heading_i);
            //telemetry.addData("PIDF", "%.4f, %.4f,%.4f,%.4f", headingPIDF.kP, headingPIDF.kI, headingPIDF.kD, headingPIDF.kF);
            //telemetry.addData("PIDF", KestrelLauncherNoTurret.motorLaunch.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));*/
            telemetry.addLine();
            KestrelLauncherNoTurret.addTelemetry(telemetry);
            limelight.addTelemetry(telemetry);

            dashboardTelemetry.addData("Pose", stephenPose);
            dashboardTelemetry.addData("H", Math.toDegrees(stephenPose.heading()));
            launcher.addDashboardTelemetry(dashboardTelemetry);

        // UPDATE
            follower.update();
            dashboardTelemetry.update();
            telemetry.update();
        }

        // Any additional methods go here

        }