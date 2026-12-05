
package org.firstinspires.ftc.teamcode.Logging;

/**
 * Represents a snapshot of the drivetrain's current state.
 *
 * <p>This class stores the power applied to each of the four
 * drivetrain motors. The values are immutable once the
 * log object is created.</p>
 */
public class DriveTrainLog {

    /** Power applied to the front left motor. */
    private final double frontLeftSidePower;

    /** Power applied to the front right motor. */
    private final double frontRightSidePower;

    /** Power applied to the back left motor. */
    private final double backLeftSidePower;

    /** Power applied to the back right motor. */
    private final double backRightSidePower;

    /**
     * Creates a new drivetrain log containing the current
     * power values of all four drivetrain motors.
     *
     * @param frontLeftSidePower  front left motor power
     * @param frontRightSidePower front right motor power
     * @param backLeftSidePower   back left motor power
     * @param backRightSidePower back right motor power
     */
    public DriveTrainLog(
            double frontLeftSidePower,
            double frontRightSidePower,
            double backLeftSidePower,
            double backRightSidePower
    ) {
        this.frontLeftSidePower = frontLeftSidePower;
        this.frontRightSidePower = frontRightSidePower;
        this.backLeftSidePower = backLeftSidePower;
        this.backRightSidePower = backRightSidePower;
    }

    public double getFrontLeftSidePower() {
        return frontLeftSidePower;
    }

    public double getFrontRightSidePower() {
        return frontRightSidePower;
    }

    public double getBackLeftSidePower() {
        return backLeftSidePower;
    }

    public double getBackRightSidePower() {
        return backRightSidePower;
    }
}
