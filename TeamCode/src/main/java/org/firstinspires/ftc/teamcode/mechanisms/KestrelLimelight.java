package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class KestrelLimelight {
    private Limelight3A limelight;
    private LLResult latest;

    public void init(HardwareMap hwMap, int pipeline) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(pipeline);
    }
    public void init(HardwareMap hwMap) {
        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
    }

    public void switchPipeline(int pipeline) { limelight.pipelineSwitch(pipeline); }
    public void start() { limelight.start(); }
    public void stop()  { limelight.stop(); }

    public void update() { latest = limelight.getLatestResult(); }

    public boolean isGood() { return latest != null && latest.isValid(); }
    public double getTx() { return isGood() ? latest.getTx() : 0; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Limelight", isGood() ? "TAG SEEN" : "no tag");
        if (isGood()) {
            telemetry.addData("tx", latest.getTx());
            telemetry.addData("ty", latest.getTy());
        }
    }


}
