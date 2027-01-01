package org.firstinspires.ftc.teamcode.Utility;

import static org.firstinspires.ftc.teamcode.Utility.DashboardConfig.TARGET_TPS;

import com.pedropathing.math.Pose;

public class AutoShoot {
    // update these via python
    public static double m = 2.26306748;
    public static double b = 1063.92213393;

    // hive coords + direction it opens at
    public static Pose lowerHive = new Pose(58, 54, 3 * Math.PI / 2);
    public static Pose upperHive = new Pose(58, 92, Math.PI / 2);

    /**
     * get the target TPS given a distance from the hive
     * @param distance: the distance  */
    public static double model(double distance) {
        TARGET_TPS = (m * distance) + b;
        return TARGET_TPS;
    }
}
