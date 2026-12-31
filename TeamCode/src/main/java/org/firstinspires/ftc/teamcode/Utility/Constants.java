
package org.firstinspires.ftc.teamcode.Utility;

// names of constants go here, import them in other files

public class Constants {
    public static final String CONTROL_HUB = "Control Hub";

    // Brownout
    public static final double MIN_VOLTAGE = 10.5;
    public static final double BROWNOUT_TIME_SECONDS = 0.1;
    public static final double BROWNOUT_RECOVERY_VOLTAGE = MIN_VOLTAGE + 0.5;

    // Intake
    public static final String YELLOW_JACKET_INTAKE = "n_m";

    // Shooter
    public static final String YELLOW_JACKET_SHOOTER = "s_m";
    public static final double TARGET_TPS = 1100;
    public static final double MIN_VELOCITY = 25.0;
    public static final double STALL_TIME_SECONDS = 0.45;

    // Indexer
    public static final String LEFT_SERVO = "i_l";
    public static final String RIGHT_SERVO = "i_r";
    public static final String VERT_SERVO = "i_v";

    // Drivetrain
    public static final String BACK_LEFT = "d_bl";
    public static final String BACK_RIGHT = "d_br";
    public static final String FRONT_LEFT = "d_fl";
    public static final String FRONT_RIGHT = "d_fr";

    public static final double DRIVETRAIN_MAX_TOTAL_CURRENT_AMPS = 18.5;
    public static final double DRIVETRAIN_CURRENT_RECOVERY_AMPS = 15.0;
    public static final double DRIVETRAIN_SAMPLE_INTERVAL_SECONDS = 0.10;
    public static final double DRIVETRAIN_RECOVERY_TIME_SECONDS = 0.75;
    public static final double DRIVETRAIN_LIMIT_POWER = 0.25;

    // Arm
    public static final String LEFT_ARM_MOTOR = "a_l";
    public static final String RIGHT_ARM_MOTOR = "a_r";


    public enum Direction {
        UP,
        DOWN
    }
}
