package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp (name = "FalconsTeleOp NT")
public class FalconsTeleOpNoTurret extends OpMode {
    Follower follower;
    KestrelLauncherNoTurret launcher;
    HeadingPIDF headingPIDF;
    public static boolean isShooting, red;
    double launchVelocity = 0;
    public static double heading_p = 0.0125, heading_i = 0.0, heading_d = 0.0015, heading_f = 0.0450;
    public static double closeVelocity = 1360, farVelocity = 1500;
    public static Pose stephenPose = new Pose(38.431, 8.3993, 270);
    //public static PIDFCoefficients headingPIDFCoefficients = new PIDFCoefficients(0,0,0,0);
    double[] stepSizes = {1.0, 0.1, 0.01, 0.001, 0.0001};
    int stepIndex;
    double angularVelocity = 0;

    FtcDashboard dashboard = FtcDashboard.getInstance();
    Telemetry dashboardTelemetry = dashboard.getTelemetry();


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        launcher = new KestrelLauncherNoTurret();
        headingPIDF = new HeadingPIDF(0,0,0,0);
        launcher.init(hardwareMap);
        KestrelLauncherNoTurret.setLoader(false);
        follower.setPose(new Pose(38.431, 8.3993, 270));//stephenPose);
    }

    @Override
    public void loop() {
        //headingPIDFCoefficients = new PIDFCoefficients(headingPIDFCoefficients);
        stephenPose = follower.pose();
        KestrelLauncherNoTurret.robotPose = stephenPose;
        launcher.update();
        headingPIDF.setCoefficients(new PIDFCoefficients(heading_p, heading_i, heading_d, heading_f));
        if (gamepad1.dpadUpWasPressed()) {
           follower.setPose(new Pose(72, 72, 0));}

           /* if (gamepad1.xWasPressed()) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            if (gamepad1.dpadUpWasPressed()) {
                //heading_p += stepSizes[stepIndex];
                KestrelLauncherNoTurret.launcher_f += stepSizes[stepIndex];
            }
            if (gamepad1.dpadDownWasPressed()) {
                //heading_p -= stepSizes[stepIndex];
                KestrelLauncherNoTurret.launcher_f -= stepSizes[stepIndex];
            }
            if (gamepad1.dpadRightWasPressed()) {
                //heading_d += stepSizes[stepIndex];
                KestrelLauncherNoTurret.launcher_p += stepSizes[stepIndex];
            }
            if (gamepad1.dpadLeftWasPressed()) {
                //heading_d -= stepSizes[stepIndex];
                KestrelLauncherNoTurret.launcher_p -= stepSizes[stepIndex];
            }*/


            // DRIVING
            /*ManualDrive.driveOrHold(
                    follower,
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    gamepad1.left_trigger_pressed ? headingPIDF.calculate(KestrelLauncherNoTurret.headingError) : -gamepad1.right_stick_x
            );*/

        if (gamepad1.left_trigger > 0.7){
            angularVelocity = headingPIDF.calculate(KestrelLauncherNoTurret.headingError);
        } else if (gamepad1.left_trigger_pressed) {
            //angularVelocity = headingPIDF.calculate();
        } else {
            angularVelocity = -gamepad1.right_stick_x;
        }

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                angularVelocity
        );

            stephenPose = follower.pose();
            KestrelLauncherNoTurret.robotPose = stephenPose;

            // LAUNCHER STUFF
            if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) {
                red = !red;
            }
            //if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) {
            //  isShooting = !isShooting;
            //}

            // INTAKE
            if (gamepad1.right_bumper || gamepad2.right_bumper) {
                if (gamepad1.a || gamepad1.b || gamepad2.a || gamepad2.b) {
                    KestrelLauncherNoTurret.motorIntake.setPower(0.6);
                } else {
                    KestrelLauncherNoTurret.motorIntake.setPower(1);
                }
            } else if (gamepad1.left_bumper || gamepad2.left_bumper) {
                KestrelLauncherNoTurret.motorIntake.setPower(-1);
            } else {
                KestrelLauncherNoTurret.motorIntake.setPower(0);
            }

            // LAUNCHER
            KestrelLauncherNoTurret.setGate(gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed || gamepad2.right_bumper);

            launcher.setTarget(red);
            launcher.update();

            if (gamepad1.a || gamepad2.a) {
                launchVelocity = closeVelocity;
            } else if (gamepad1.b || gamepad2.b) {
                launchVelocity = farVelocity;
            } else if (gamepad1.y || gamepad2.y) {
                launchVelocity = -1000;
            } else {
                //KestrelLauncherNoTurret.setLauncher(isShooting);
                launchVelocity = 0;
            }
            KestrelLauncherNoTurret.targetVelocity = launchVelocity;
            KestrelLauncherNoTurret.setLauncher(launchVelocity);
            //KestrelLauncherNoTurret.motorLaunch.setVelocity(launchVelocity);
            //KestrelLauncherNoTurret.motorLaunch.setPower(gamepad1.a ? 1:0);

            // LOADER
            KestrelLauncherNoTurret.setLoader(gamepad1.x || gamepad2.x);

            // TELEMETRY
            telemetry.addData("X", stephenPose.x());
            telemetry.addData("Y", stephenPose.y());
            telemetry.addData("Heading", Math.toDegrees(stephenPose.heading()));
            telemetry.addLine();
            telemetry.addData("stepSize", "%.4f (X/Y)", stepSizes[stepIndex]);
            telemetry.addData("P", "%.4f (Dpad U/D)", KestrelLauncherNoTurret.launcher_p);
            telemetry.addData("F","%.4f (Dpad L/R)", KestrelLauncherNoTurret.launcher_f);
            //telemetry.addData("P", "%.4f (Dpad U/D)", heading_p);
            //telemetry.addData("D", "%.4f (Dpad L/R)", heading_d);
            //telemetry.addData("F", "%.4f (Dpad U/D)", heading_f);
            //telemetry.addData("pidf", "%.4f, %.4f,%.4f,%.4f", headingPIDF.kP, headingPIDF.kI, headingPIDF.kD, headingPIDF.kF);
            telemetry.addData("pidf", KestrelLauncherNoTurret.motorLaunch.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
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