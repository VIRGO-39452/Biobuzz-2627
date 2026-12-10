
package org.firstinspires.ftc.teamcode.Logging;

/**
 * Represents a snapshot of the arm's current state.
 *
 * <p>This class stores the commanded positions of both
 * arm servos. The values are immutable once the log
 * object is created.</p>
 */
public class ArmLog {

    /** Current position of the left arm servo. */
    private final double leftPosition;

    /** Current position of the right arm servo. */
    private final double rightPosition;

    /**
     * Creates a new arm log containing the current
     * positions of both arm servos.
     *
     * @param leftPosition  position of the left arm servo
     * @param rightPosition position of the right arm servo
     */
    public ArmLog(double leftPosition, double rightPosition) {
        this.leftPosition = leftPosition;
        this.rightPosition = rightPosition;
    }

    /**
     * Returns the current position of the left arm servo.
     *
     * @return the left servo's position, ranging from 0.0 to 1.0
     */
    public double getLeftPosition() {
        return this.leftPosition;
    }

    /**
     * Returns the current position of the right arm servo.
     *
     * @return the right servo's position, ranging from 0.0 to 1.0
     */
    public double getRightPosition() {
        return this.rightPosition;
    }
}
