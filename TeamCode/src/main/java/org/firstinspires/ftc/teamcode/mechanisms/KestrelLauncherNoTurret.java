package org.firstinspires.ftc.teamcode.mechanisms;


import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.function.BooleanSupplier;

@Config
public class KestrelLauncherNoTurret {
    static DcMotorEx motorLaunch;
    static DcMotorEx motorIntake;
    public static Servo servoGate, indicatorLight;
    public static Servo servoLoader;
    public static double launcher_p = 60, launcher_f = 12.2;
    public static double gateOpen = 0.46, gateClosed = 0.64;
    public static double loaderUp = 0.652, loaderDown = 0.24;
    public static Pose robotPose = new Pose(0,0);


    static int shotsRemaining = 0;

    public void init(HardwareMap hwMap) {
        shotsRemaining = 0;

        motorLaunch = hwMap.get(DcMotorEx.class, "launch");
        motorIntake = hwMap.get(DcMotorEx.class, "intake");
        servoGate = hwMap.get(Servo.class, "gate");
        indicatorLight = hwMap.get(Servo.class, "light");
        servoLoader = hwMap.get(Servo.class, "loader");


        motorLaunch.setDirection(DcMotorSimple.Direction.FORWARD);
        motorIntake.setDirection(DcMotorSimple.Direction.REVERSE);

        //motorLaunch.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorIntake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        motorLaunch.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        motorLaunch.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motorLaunch.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(launcher_p, 0, 0, launcher_f));
    }

    public static Pose blueTarget = new Pose(59,51),
            redTarget = new Pose(83,91),
            currentTarget = new Pose(83,91);

    static double targetDistance = 0;
    static double targetHeading = 0;
    public static double targetVelocity = 2000;
    public static double headingError = 0, velocityError = 0;
    boolean red = true;
    public void setTarget(boolean Red) {
        red = Red;
    }

    public void update() {
        if (robotPose.y() < 71) {
            blueTarget = new Pose (59, 51);
            redTarget = new Pose (83, 51);
        } else {
            blueTarget = new Pose (59, 91);
            redTarget = new Pose (83, 91);
        }
        if (red) {
            currentTarget = redTarget;
        } else {
            currentTarget = blueTarget;
        }

        targetDistance = calculateDistance(currentTarget.x(), currentTarget.y(), robotPose.x(), robotPose.y());
        targetHeading = normalizeAngle(Math.toDegrees(Math.atan2(currentTarget.y() - robotPose.y(),  currentTarget.x() - robotPose.x())) - 180);

        motorLaunch.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(launcher_p, 0, 0, launcher_f));

        //targetVelocity = 2000;
        targetVelocity = 33 * targetDistance + 500;
        if (targetVelocity < 1500) {targetVelocity = 1500;}

        headingError = determineRotationDirection(Math.toDegrees(robotPose.heading()), targetHeading);
        velocityError = targetVelocity - motorLaunch.getVelocity();
    }

    private final ElapsedTime stateTimer = new ElapsedTime();

    private enum LaunchState {
        IDLE,
        LAUNCH
    }
    private static LaunchState launchState = LaunchState.IDLE;

    static boolean isDone = false;
    public void updateShooter(double targetVelocity) {
        // For Auto
        switch(launchState) {
            case IDLE:
                if (shotsRemaining > 0) {
                    stateTimer.reset();
                    openGate();
                    setIntake(0);
                    launchState = LaunchState.LAUNCH;
                    isDone = false;
                }
                break;
            case LAUNCH:
                if (shotsRemaining > 0) {
                    if (Math.abs(targetVelocity - motorLaunch.getVelocity()) < 100) {//) && Math.abs(headingError) < 5) {
                        if (stateTimer.seconds() < 0.31){
                            setIntake(0.5);
                        } else {
                            shotsRemaining -= 1;
                            stateTimer.reset();
                        }
                        isDone = false;
                    }
                } else {
                    setIntake(0);
                    setLauncher(0);
                    closeGate();
                    stateTimer.reset();
                    launchState = LaunchState.IDLE;
                    isDone = true;
                }
        }
    }
    public static Command shootBalls(int balls) {
        return Command.build()
                .setStart(() -> shotsRemaining = balls)
                .setDone(() -> isDone);//launchState == LaunchState.IDLE);
    }

    public static Command spinUpLauncher = Command.build()
                .setStart(() -> setLauncher(true))
                .setDone(() -> true);
    public static Command spinUpLauncher(double velocity) {
        return Command.build()
                .setStart(() -> setLauncher(velocity))
                .setDone(() -> true);
    }

    public static Command setIntakePower(double power) {
        return Command.build()
                .setStart(() -> setIntake(power))
                .setDone(() -> true);}

    public static Command raiseLoader = Command.build()
                .setStart(() -> setLoader(false))
                .setDone(() -> true);

    public static Command lowerLoader = Command.build()
                .setStart(() -> setLoader(true))
                .setDone(() -> true);

    public static Command wait67(double seconds) {
        final ElapsedTime waitTimer = new ElapsedTime();
        return Command.build()
                .setStart(waitTimer::reset)
                .setDone(() -> waitTimer.seconds() >= seconds);}

    /*public static Command waitForTip(KestrelLimelight limelight, double timeout) {
        return race(
                waitUntil(limelight::isGood),
                waitMs(timeout*1000)
        );
    }*/

    public static Command waitForTip(KestrelLimelight limelight, double timeoutSeconds) {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setDone(() -> limelight.isGood() || timer.seconds() >= timeoutSeconds);
    }

    private boolean hiveTipped(KestrelLimelight limelight) {
        return limelight.isGood() /* && your tip condition */;
    }


// LAUNCHER
    public static void setLauncher(boolean isShooting) {motorLaunch.setVelocity(isShooting ? targetVelocity : 0);}
    public static void setLauncher(double velocity) {motorLaunch.setVelocity(velocity);}

// INTAKE
    public static void setIntake(double power) {motorIntake.setPower(power);}
    public static double getIntakeCurrent() {return motorIntake.getCurrent(CurrentUnit.AMPS);}

// GATE SERVO

    public static void openGate() {servoGate.setPosition(gateOpen);}
    public static void closeGate() {servoGate.setPosition(gateClosed);}

    public static void setGate(boolean open) {servoGate.setPosition(open ? gateOpen : gateClosed);}
    public static void setGate(double pose) {servoGate.setPosition(pose);}

// LIGHT

    public static void setLight(double color) {indicatorLight.setPosition(color);}
    public static Command setLightColor(double color) {
        return Command.build()
                .setStart(() -> setLight(color))
                .setDone(() -> true);
    }

// LOADER
    public static void setLoader(boolean down) {servoLoader.setPosition(down ? loaderDown : loaderUp);}
    public static void setLoader(double pose) {servoLoader.setPosition(pose);}

    public static void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Target Pose", currentTarget);
        telemetry.addData("Target Distance", targetDistance);
        telemetry.addData("Target Heading", targetHeading);
        telemetry.addLine();
        telemetry.addData("Launch target vel", targetVelocity);
        telemetry.addData("Launch actual vel", motorLaunch.getVelocity());
        telemetry.addData("velocityError", velocityError);
        telemetry.addData("current", motorIntake.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("shots remaining", shotsRemaining);
    }
    public void addDashboardTelemetry(Telemetry telemetry) {
        telemetry.addData("Target Pose", currentTarget);
        telemetry.addData("Target Distance", targetDistance);
        telemetry.addData("Target Heading", targetHeading);
        telemetry.addLine();
        telemetry.addData("Launch target vel", targetVelocity);
        telemetry.addData("Launch actual vel", motorLaunch.getVelocity());
    }

    public static double calculateDistance(double x1, double y1, double x2, double y2) {
        return Math.sqrt(Math.pow(x2 - x1, 2) + Math.pow(y2 - y1, 2));
    }
    public static double normalizeAngle(double angle) {
        return ((angle % 360) + 360) % 360;
    }
    public static double determineRotationDirection(double current, double target) {
        double clockwiseDegrees;
        double counterclockwiseDegrees;

        // Determine the larger of the two headings
        if (target > current) {
            counterclockwiseDegrees = target - current;
            clockwiseDegrees = 360 - counterclockwiseDegrees;
        } else {
            clockwiseDegrees = current - target;
            counterclockwiseDegrees = 360 - clockwiseDegrees;
        }
        if (clockwiseDegrees < counterclockwiseDegrees) {
            return -clockwiseDegrees;
        } else {
            return counterclockwiseDegrees;
        }
    }
}
