package org.firstinspires.ftc.teamcode.Utility;

import com.pedropathing.math.Pose;

public class AutoShoot {
    // update these via python
    public static double m = 2.26306747918420292365;
    public static double b = 1063.92213392565463436767;

    // hive coords + direction it opens at
    public static Pose lowerHive = new Pose(58, 54, 3 * Math.PI / 2);
    public static Pose upperHive = new Pose(58, 92, Math.PI / 2);

    /**
     * get the target TPS given a distance from the hive
     * @param distance: the distance  */
    public static double model(double distance) {
        return (m * distance) + b;
    }

    //TODO maybe change the method above with the one below for both TeleOp and Autonomous

    /*
    public static double model(double distance) {
        TARGET_TPS = (m * distance) + b;
        return TARGET_TPS;
    }*/
}
