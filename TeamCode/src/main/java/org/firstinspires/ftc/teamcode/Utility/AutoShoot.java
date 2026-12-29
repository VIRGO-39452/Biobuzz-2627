package org.firstinspires.ftc.teamcode.Utility;

import com.pedropathing.math.Pose;

public class AutoShoot {
    // update these via python
    public static double m = 0.0;
    public static double b = 0.0;

    // hive coords + direction it opens at
    public static Pose lowerHive = new Pose(58, 54, 3 * Math.PI / 2);
    public static Pose upperHive = new Pose(58, 92, Math.PI / 2);

    /**
     * get the target TPS given a distance from the hive
     * @param distance: the distance  */
    public static double model(double distance) {
        return (m * distance) + b;
    }
}
