package org.firstinspires.ftc.teamcode.Logging;

/**
 * Stores the current state of the intake subsystem for logging purposes.
 *
 * <p>Contains the activation states of the left servo, right servo,
 * and Gecko wheels, along with the current power being applied
 * to the intake.</p>
 */
public class IntakeLog {

    /** The TPS currently being applied to the intake. */
    private final double TPS;

    /**
     * Constructs an IntakeLogs object containing the current intake state.
     *
     * @param TPS the current intake power
     */
    public IntakeLog(
            double TPS
    ) {
        this.TPS = TPS;
    }

    /**
     * Returns the current intake power.
     *
     * @return the intake power
     */
    public double getTPS() {
        return TPS;
    }

    /**
     * Returns a string representation of the current intake state.
     *
     * @return a formatted string containing all intake log values
     */
    @Override
    public String toString() {
        return "IntakeLogs{" +
                "TPS=" + TPS +
                '}';
    }
}

