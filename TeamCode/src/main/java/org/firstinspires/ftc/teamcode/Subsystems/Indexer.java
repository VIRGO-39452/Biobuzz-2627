package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Utility.Constants.LEFT_SERVO;
import static org.firstinspires.ftc.teamcode.Utility.Constants.RIGHT_SERVO;
import static org.firstinspires.ftc.teamcode.Utility.Constants.VERT_SERVO;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Logging.IndexerLog;
/**
 * Represents the indexer subsystem of the robot.
 *
 * <p>The indexer uses a continuous rotation servo to move game
 * elements through the indexing mechanism. This class provides
 * methods to control the servo's power, stop the indexer, and
 * retrieve its current state for logging.</p>
 */
public class Indexer {

    /**
     * The continuous rotation servo responsible for operating
     * the indexer mechanism.
     */
    private final CRServo m_left;
    private final CRServo m_right;
    private final CRServo m_vertical;

    /**
     * Initializes the indexer subsystem by mapping its continuous
     * rotation servo from the FTC hardware configuration.
     *
     * @param hardwareMap the hardware map used to retrieve the
     *                   indexer servo
     */
    public Indexer(HardwareMap hardwareMap) {
        m_left = hardwareMap.get(CRServo.class, LEFT_SERVO);
        m_right = hardwareMap.get(CRServo.class, RIGHT_SERVO);
        m_vertical = hardwareMap.get(CRServo.class, VERT_SERVO);
    }

    /**
     * Starts or operates the indexer at the specified power.
     *
     * <p>Power values range from -1.0 to 1.0, where the sign
     * determines the direction of rotation and the magnitude
     * determines the speed.</p>
     *
     */
    public void startIndexer(double leftPower,
                             double rightPower,
                             double vertPower) {
        m_left.setPower(-leftPower);
        m_right.setPower(rightPower);
        m_vertical.setPower(vertPower);
    }

    /**
     * Stops the indexer by setting the servo power to zero.
     */
    public void stop() {
        m_right.setPower(0.0);
        m_left.setPower(0.0);
        m_vertical.setPower(0.0);
    }

    // TODO verify if encoders are used in this subsystem to add stalling and brownout detection

    /**
     * Retrieves the current state of the indexer for logging.
     *
     * <p>The returned log contains the servo's current power
     * and whether the indexer is currently operating.</p>
     *
     * @return an {@link IndexerLog} containing the indexer's
     *         current power and operational state
     */

    // TODO revise IndexerLog.java
    public IndexerLog logging() {

        double leftPower = m_left.getPower();
        double rightPower = m_right.getPower();
        double vertPower = m_vertical.getPower();

        return new IndexerLog(
                leftPower,
                rightPower,
                vertPower,
                Math.abs(leftPower) > 0.001,
                Math.abs(rightPower) > 0.001,
                Math.abs(vertPower) > 0.001
        );
    }
}