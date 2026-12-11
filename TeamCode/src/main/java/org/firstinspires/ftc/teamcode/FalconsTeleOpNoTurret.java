package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.mechanisms.Flower.findClosest;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.headingError;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.servoGate;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setGate;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setIntake;
import static org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret.setLauncher;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.Flower;
import org.firstinspires.ftc.teamcode.mechanisms.HeadingPIDF;
import org.firstinspires.ftc.teamcode.mechanisms.KestrelLauncherNoTurret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Arrays;
import java.util.List;

@Config
@TeleOp (name = "FalconsTeleOp NT")
public class FalconsTeleOpNoTurret extends OpMode {
    Follower follower;
    KestrelLauncherNoTurret launcher;
    HeadingPIDF headingPIDF;
    public static boolean isShooting, red, driveOnHold = false;
    public static double
            heading_p = 0.0130, heading_i = 0.0001, heading_d = 0.00147, heading_f = 0.0550,
            closeVelocity = 2130, farVelocity = 2600;
    public static Pose stephenPose = new Pose(38.431, 8.3993, Math.toRadians(270)), resetPose = new Pose(38.431, 8.3993, Math.toRadians(270));
    double[] stepSizes = {1.0, 0.1, 0.01, 0.001, 0.0001};
    int stepIndex;
    double angularVelocity = 0, servoPose = 0.5;



    FtcDashboard dashboard = FtcDashboard.getInstance();
    Telemetry dashboardTelemetry = dashboard.getTelemetry();


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launcher = new KestrelLauncherNoTurret();
        headingPIDF = new HeadingPIDF(0,0,0,0);
        launcher.init(hardwareMap);
        KestrelLauncherNoTurret.setLoader(false);
        follower.setPose(stephenPose);
    }

    @Override
    public void loop() {
        stephenPose = follower.pose();
        KestrelLauncherNoTurret.robotPose = stephenPose;
        launcher.update();
        headingPIDF.setCoefficients(new PIDFCoefficients(heading_p, heading_i, heading_d, heading_f));
        if (gamepad1.dpadUpWasPressed()) {
           follower.setPose(resetPose);
        }



            /*if (gamepad1.xWasPressed()) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            if (gamepad1.dpadUpWasPressed()) {
                heading_p += stepSizes[stepIndex];
                //KestrelLauncherNoTurret.launcher_f += stepSizes[stepIndex];
            }
            if (gamepad1.dpadDownWasPressed()) {
                heading_p -= stepSizes[stepIndex];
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
                angularVelocity = headingPIDF.calculate(headingError);
            } else if (gamepad1.x) {
                angularVelocity = headingPIDF.calculate(targetF.id * 90 - stephenPose.heading());
            } else {
                angularVelocity = -gamepad1.right_stick_x;
            }

            //driveOnHold = gamepad1.dpadLeftWasPressed() != driveOnHold;

            if (driveOnHold && !gamepad1.dpadUpWasPressed()) {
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
            red = (gamepad1.dpadDownWasPressed() || gamepad2.dpadUpWasPressed()) != red;
            // isShooting = (gamepad1.yWasPressed() || gamepad2.yWasPressed()) != isShooting;

        // INTAKE
            if (gamepad1.right_bumper || gamepad2.right_bumper) {
                if (gamepad1.a || gamepad1.b || gamepad2.a || gamepad2.b && (gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed)) {
                    if (Math.abs(headingError) < 2) {
                        setIntake(0.9);
                    } else {
                        setIntake(0);
                    }
                } else {
                    setIntake(1);
                }
            } else if (gamepad1.left_bumper || gamepad2.left_bumper) {
                setIntake(-1);
            } else {
                setIntake(0);
            }


        // LAUNCHER
            servoPose += gamepad1.dpadUpWasPressed() ? 0.04 : 0;
            servoPose -= gamepad1.dpadDownWasPressed() ? 0.04 : 0;
            //setGate(gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed || gamepad2.right_bumper);
            servoGate.setPosition(servoPose);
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
            } else {
                launchVelocity = 0;
            }
            KestrelLauncherNoTurret.targetVelocity = launchVelocity;
            setLauncher(launchVelocity);

        // LOADER
            KestrelLauncherNoTurret.setLoader(gamepad1.x || gamepad2.x);

        // TELEMETRY
            telemetry.addData("X", stephenPose.x());
            telemetry.addData("Y", stephenPose.y());
            telemetry.addData("Heading", Math.toDegrees(stephenPose.heading()));
            telemetry.addLine();
            /*telemetry.addData("stepSize", "%.4f (X/Y)", stepSizes[stepIndex]);
            telemetry.addData("P", "%.4f (Dpad U/D)", KestrelLauncherNoTurret.launcher_p);
            telemetry.addData("F","%.4f (Dpad L/R)", KestrelLauncherNoTurret.launcher_f);
            telemetry.addData("P", "%.4f (Dpad U/D)", heading_p);
            telemetry.addData("D", "%.4f (Dpad L/R)", heading_d);
            telemetry.addData("F", "%.4f (Dpad U/D)", heading_f);
            telemetry.addData("pidf", "%.4f, %.4f,%.4f,%.4f", headingPIDF.kP, headingPIDF.kI, headingPIDF.kD, headingPIDF.kF);
            telemetry.addData("pidf", KestrelLauncherNoTurret.motorLaunch.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));*/
            telemetry.addData("gatePos", servoGate.getPosition());
            telemetry.addData("servoPose1", servoPose);
            telemetry.addLine();
            launcher.addTelemetry(telemetry);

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