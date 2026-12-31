package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Utility.Constants.BROWNOUT_RECOVERY_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Utility.Constants.BROWNOUT_TIME_SECONDS;
import static org.firstinspires.ftc.teamcode.Utility.Constants.CONTROL_HUB;
import static org.firstinspires.ftc.teamcode.Utility.Constants.MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.Utility.Constants.MIN_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Utility.Constants.STALL_TIME_SECONDS;
import static org.firstinspires.ftc.teamcode.Utility.Constants.YELLOW_JACKET_INTAKE;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.ElectricalSafeguards;
import org.firstinspires.ftc.teamcode.Logging.IntakeLog;

public class Intake implements ElectricalSafeguards {
    private final DcMotorEx m_yellowjacket;
    private final VoltageSensor voltageSensor;
    public static final int MAX_COOLDOWN_RETRIES = 2;
    public int numRetries = 0;
    private static final double CURRENT_ALERT_AMPS = 7.0;
    private double power = 0.0;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private boolean stallTimerStarted = false;
    private final ElapsedTime stallCooldownTimer = new ElapsedTime();
    private boolean inStallCooldown = false;
    private static final double STALL_COOLDOWN_SECONDS = 2.0;
    private final ElapsedTime overCurrentTimer = new ElapsedTime(); // checks whether current is stable
    private boolean inOverCurrentState = false;
    private static final double OVERCURRENT_TIME_SECONDS = 0.5;
    private final ElapsedTime brownoutTimer = new ElapsedTime();
    private boolean brownoutTimerStarted = false;
    private boolean inBrownoutState = false;
    private boolean wasRunning = false;

    public Intake(HardwareMap hardwareMap) {
        m_yellowjacket = hardwareMap.get(DcMotorEx.class, YELLOW_JACKET_INTAKE);
        m_yellowjacket.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_yellowjacket.setDirection(DcMotorSimple.Direction.FORWARD);
        m_yellowjacket.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        m_yellowjacket.setCurrentAlert(CURRENT_ALERT_AMPS, CurrentUnit.AMPS);

        voltageSensor = resolveVoltageSensor(hardwareMap);
    }

    private VoltageSensor resolveVoltageSensor(HardwareMap hardwareMap) {
        try {
            return hardwareMap.get(VoltageSensor.class, CONTROL_HUB);
        } catch (IllegalArgumentException ignored) {
            return hardwareMap.voltageSensor.iterator().hasNext()
                    ? hardwareMap.voltageSensor.iterator().next()
                    : null;
        }
    }

    public boolean isBusy() {
        return m_yellowjacket.isBusy();
    }

    public void runIntake(double power) {
        if (Math.abs(power) <= 0.01) {
            stopIntake();
            return;
        }

        if (numRetries >= MAX_COOLDOWN_RETRIES) {
            m_yellowjacket.setPower(0.0);
            wasRunning = false;
            return;
        }

        if (inStallCooldown) {
            m_yellowjacket.setPower(0.0);

            if (stallCooldownTimer.seconds() < STALL_COOLDOWN_SECONDS) {
                return;
            }

            wasRunning = false;
            inStallCooldown = false;

        }

        if (inOverCurrentState) {
            m_yellowjacket.setPower(0.0);
            wasRunning = false;
            return;
        }

        if (isBrownout()) {
            m_yellowjacket.setPower(0.0);
            wasRunning = false;
            return;
        }

        if (!wasRunning) {
            stallTimer.reset();
            overCurrentTimer.reset();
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

        double velocity = Math.abs(m_yellowjacket.getVelocity());

        if (isOverCurrent() && velocity >= MIN_VELOCITY) {
            if (overCurrentTimer.seconds() >= OVERCURRENT_TIME_SECONDS) {
                m_yellowjacket.setPower(0.0);
                inOverCurrentState = true;
                wasRunning = false;
                return;
            }
        }
        else {
            overCurrentTimer.reset();
        }

        m_yellowjacket.setPower(-power);
    }

    public void stopIntake() {
        m_yellowjacket.setPower(0.0);
        wasRunning = false;
        stallTimerStarted = false;
        inStallCooldown = false;
        inBrownoutState = false;
        brownoutTimerStarted = false;
        inOverCurrentState = false;
        numRetries = 0;
        stallTimer.reset();
        stallCooldownTimer.reset();
        brownoutTimer.reset();
        overCurrentTimer.reset();
    }

    @Override
    public boolean isStalled() {
        boolean powerCommanded = Math.abs(m_yellowjacket.getPower()) > 0.01 && !inBrownoutState;
        boolean lowVelocity = Math.abs(m_yellowjacket.getVelocity()) < MIN_VELOCITY;
        boolean stallCondition = powerCommanded && isOverCurrent() && lowVelocity;

        if (stallCondition) {
            if (!stallTimerStarted) {
                stallTimer.reset();
                stallTimerStarted = true;
                return false;
            }
            return stallTimer.seconds() >= STALL_TIME_SECONDS;
        }

        stallTimer.reset();
        stallTimerStarted = false;
        return false;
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
                    return true;
                }
            } else {
                brownoutTimer.reset();
                brownoutTimerStarted = false;
            }
            return false;
        }

        if (voltage >= BROWNOUT_RECOVERY_VOLTAGE) {
            inBrownoutState = false;
            brownoutTimer.reset();
            brownoutTimerStarted = false;
            return false;
        }

        return inBrownoutState;
    }

    @Override
    public boolean isOverCurrent() {
        return m_yellowjacket.isOverCurrent();
    }

    @Override
    public double getVoltage() {
        return voltageSensor != null ? voltageSensor.getVoltage() : 0.0;
    }

    @Override
    public double getCurrent() {
        return Math.abs(m_yellowjacket.getCurrent(CurrentUnit.AMPS));
    }

    public IntakeLog logging() {
        return new IntakeLog(m_yellowjacket.getVelocity());
    }
}