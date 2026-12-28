package org.firstinspires.ftc.teamcode.Logging;

/**
 * Represents a snapshot of the indexer's current state.
 *
 * <p>This class stores the power and operational state of
 * both indexer servos. The values are immutable once the
 * log object is created.</p>
 */
public class IndexerLog {

    /** Power applied to the left indexer servo. */
    private final double leftPower;

    /** Power applied to the right indexer servo. */
    private final double rightPower;

    /** Power applied to the vertical indexer servo. */
    private final double vertPower;

    /** Whether the left indexer servo is operating. */
    private final boolean isLeftOn;

    /** Whether the right indexer servo is operating. */
    private final boolean isRightOn;

    /** Whether the vertical indexer servo is operating. */
    private final boolean isVertOn;

    /**
     * Creates a new indexer log containing the specified state.
     *
     * @param leftPower  power applied to the left servo
     * @param rightPower power applied to the right servo
     * @param isLeftOn   whether the left servo is operating
     * @param isRightOn  whether the right servo is operating
     */
    public IndexerLog(
            double leftPower,
            double rightPower,
            double vertPower,
            boolean isLeftOn,
            boolean isRightOn,
            boolean isVertOn
    ) {
        this.leftPower = leftPower;
        this.rightPower = rightPower;
        this.vertPower = vertPower;
        this.isLeftOn = isLeftOn;
        this.isRightOn = isRightOn;
        this.isVertOn = isVertOn;
    }

    /** @return the left servo's power, ranging from -1.0 to 1.0 */
    public double getLeftPower() {
        return this.leftPower;
    }

    /** @return the right servo's power, ranging from -1.0 to 1.0 */
    public double getRightPower() {
        return this.rightPower;
    }

    /** @return the vertical servo's power, ranging from -1.0 to 1.0 */
    public double getVertPower() {
        return this.vertPower;
    }

    /** @return true if the left servo is operating */
    public boolean isLeftOn() {
        return this.isLeftOn;
    }

    /** @return true if the right servo is operating */
    public boolean isRightOn() {
        return this.isRightOn;
    }

    /** @return true if the vertical servo is operating */
    public boolean isVertOn() {
        return this.isVertOn;
    }
}
