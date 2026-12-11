package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.math.Pose;

import java.util.List;

public class Flower {
    public final int id;
    public final double x, y;   // inches, same frame as the pose
    public Flower(int id, double x, double y) { this.id = id; this.x = x; this.y = y; }

    public static Flower findClosest(List<Flower> flowers, Pose robotPose) {

        Flower closest = null;
        double closestDist = Double.POSITIVE_INFINITY;

        for (Flower f : flowers) {
            double dist = Math.hypot(f.x - robotPose.x(), f.y - robotPose.y());
            if (dist < closestDist) {
                closestDist = dist;
                closest = f;
            }
        }
        return closest;   // null if the list is empty
    }
}
