
package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Constants.BROWNOUT_RECOVERY_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Constants.MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.Constants.MIN_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Constants.CONTROL_HUB;
import static org.firstinspires.ftc.teamcode.Constants.YELLOW_JACKET_SHOOTER;
import static org.firstinspires.ftc.teamcode.Constants.BROWNOUT_TIME_SECONDS;
import static org.firstinspires.ftc.teamcode.Constants.BROWNOUT_SHUTOFF_SECONDS;
import static org.firstinspires.ftc.teamcode.Constants.STALL_TIME_SECONDS;
import static org.firstinspires.ftc.teamcode.Constants.MAX_CURRENT;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.ElectricalSafeguards;
import org.firstinspires.ftc.teamcode.Logging.ShooterLog;

public class Shooter implements ElectricalSafeguards {

    private final DcMotorEx m_yellowjacket;
    private final VoltageSensor m_voltageSensor;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime brownoutTimer = new ElapsedTime();
    private final ElapsedTime brownoutDurationTimer = new ElapsedTime();
    private final ElapsedTime overCurrentTimer = new ElapsedTime();

    private boolean wasRunning = false;
    private final double TPR = 28.0;
    private final ElapsedTime stallCooldownTimer = new ElapsedTime();

    private boolean inStallCooldown = false;
    private boolean inBrownoutState = false;
    private boolean brownoutTimerStarted = false;
    private boolean inOverCurrentState = false;

    private static final double STALL_COOLDOWN_SECONDS = 2.0;
    private static final double OVERCURRENT_TIME_SECONDS = 0.5;

    public static final int MAX_COOLDOWN_RETRIES = 2;
    public int numRetries = 0;

    /**
     * make a new shooter subsystem
     *
     * @param hardwareMap - hardware map
     */

    // TODO fix brownout and stalling code (its not functional right now)
    public Shooter(HardwareMap hardwareMap) {
        m_yellowjacket = hardwareMap.get(DcMotorEx.class, YELLOW_JACKET_SHOOTER);
        m_voltageSensor = hardwareMap.get(VoltageSensor.class, CONTROL_HUB);
        m_yellowjacket.setDirection(DcMotorEx.Direction.FORWARD); // TODO verify direction
        m_yellowjacket.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_yellowjacket.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        m_yellowjacket.setVelocityPIDFCoefficients( // update
                1.172,
                0.117,
                0.0,
                11.719
        );
    }

    /**
     * runs the shooter
     *
     * @param targetRPM - set the targetRPM to run the shooter
     *                    (negative runs backwards, positive runs forward)
     */

    // might need to make another method and could change a lot of TeleOp
    public void runShooter(double targetRPM) {

        if (numRetries >= MAX_COOLDOWN_RETRIES) {
            m_yellowjacket.setPower(0.0);
            wasRunning = false;
            return;
        }

        // cooldown so the shooter motor can recover
        if (inStallCooldown) {
            m_yellowjacket.setPower(0.0);

            if (stallCooldownTimer.seconds() < STALL_COOLDOWN_SECONDS) {
                return;
            }

            inStallCooldown = false;
            wasRunning = false;
        }

        // overcurrent fault protection
        if (inOverCurrentState) {
            m_yellowjacket.setPower(0.0);
            wasRunning = false;
            return;
        }

        // brownout protection
        if (isBrownout()) {
            m_yellowjacket.setPower(0.0);
            wasRunning = false;
            return;
        }

        if (!wasRunning) {
            stallTimer.reset();
            wasRunning = true;
        }

        // overcurrent detection
        if (isOverCurrent()) {
            m_yellowjacket.setPower(0.0);
            inOverCurrentState = true;
            wasRunning = false;
            return;
        }

        if (isStalled()) {
            m_yellowjacket.setPower(0.0);
            inStallCooldown = true;
            stallCooldownTimer.reset();
            numRetries++;
            wasRunning = false;
            return;
        }

        if (!wasRunning) {
            stallTimer.reset();
            wasRunning = true;
        }

        if (isStalled()) {
            m_yellowjacket.setPower(0.0);
            inStallCooldown = true;
            stallCooldownTimer.reset();
            numRetries++;
            wasRunning = false;
            return;
        }

        if (m_yellowjacket.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            m_yellowjacket.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        double ticksPerSecond = (targetRPM * TPR) / 60.0;
        m_yellowjacket.setVelocity(-ticksPerSecond);
    }

    public void stopShooter() {
        m_yellowjacket.setPower(0.0);
        wasRunning = false;
        inStallCooldown = false;
        inBrownoutState = false;
        inOverCurrentState = false;
        numRetries = 0;
        stallCooldownTimer.reset();
        brownoutDurationTimer.reset();
        overCurrentTimer.reset();
    }

    // check if yellow jacket motor is stalled or not
    // uses timer to prevent motor stopping on start
    @Override
    public boolean isStalled() {
        double velocity = Math.abs(m_yellowjacket.getVelocity());
        double current = getCurrent();

        boolean motorCommanded = wasRunning && !inBrownoutState;

        boolean stallCondition =
                motorCommanded &&
                        current > MAX_CURRENT &&
                        velocity < MIN_VELOCITY;

        if (stallCondition) {
            return stallTimer.seconds() >= STALL_TIME_SECONDS;
        } else {
            stallTimer.reset();
            return false;
        }
    }

    // check if yellow jacket motor is drawing excessive current
    @Override
    public boolean isOverCurrent() {

        double current = getCurrent();

        boolean motorCommanded = wasRunning && !inBrownoutState;

        boolean overCurrentCondition =
                motorCommanded &&
                        current > MAX_CURRENT;

        if (overCurrentCondition) {
            return overCurrentTimer.seconds() >= OVERCURRENT_TIME_SECONDS;
        } else {
            overCurrentTimer.reset();
            return false;
        }
    }

    // get current
    @Override
    public double getCurrent() {
        return m_yellowjacket.getCurrent(CurrentUnit.AMPS);
    }

    // get voltage
    @Override
    public double getVoltage() {
        return m_voltageSensor.getVoltage();
    }

    @Override
    public boolean isBrownout() {
        double voltage = getVoltage();

        if (!inBrownoutState) {
            if (voltage < MIN_VOLTAGE) {

                if (!brownoutTimerStarted) {
                    brownoutTimer.reset();
                    brownoutTimerStarted = true;
                }

                if (brownoutTimer.seconds() >= BROWNOUT_TIME_SECONDS) {
                    inBrownoutState = true;
                    brownoutDurationTimer.reset();
                }

            } else {
                brownoutTimer.reset();
                brownoutTimerStarted = false;
            }

        } else {

            if (voltage >= BROWNOUT_RECOVERY_VOLTAGE) {
                inBrownoutState = false;
                brownoutTimer.reset();
                brownoutTimerStarted = false;
            }

        }

        return inBrownoutState;
    }

    /**
     * Retrieves the current shooter state for logging.
     *
     * @return a ShooterLog object containing the shooter's power
     *         and whether it is on
     */
    public ShooterLog logging() {
        double power = m_yellowjacket.getPower();

        return new ShooterLog(
                power,
                Math.abs(power) > 0.001,
                m_yellowjacket.getVelocity()
        );
    }
}
