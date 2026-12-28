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
    private final VoltageSensor m_voltageSensor;

    public static final int MAX_COOLDOWN_RETRIES = 2;
    public int numRetries = 0;

    private static final double CURRENT_ALERT_AMPS = 7.0;

    private double power = 0.0;

    private final ElapsedTime stallTimer = new ElapsedTime();
    private boolean stallTimerStarted = false;

    private final ElapsedTime brownoutTimer = new ElapsedTime();
    private boolean brownoutTimerStarted = false;
    private boolean inBrownoutState = false;

    public Intake(HardwareMap hardwareMap) {
        m_yellowjacket = hardwareMap.get(DcMotorEx.class, YELLOW_JACKET_INTAKE);
        m_yellowjacket.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_yellowjacket.setDirection(DcMotorSimple.Direction.FORWARD);
        m_yellowjacket.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        m_yellowjacket.setCurrentAlert(CURRENT_ALERT_AMPS, CurrentUnit.AMPS);

        m_voltageSensor = resolveVoltageSensor(hardwareMap);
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

    public void runIntake(double power) {
        this.power = power;
        m_yellowjacket.setPower(-power);
    }

    public void stopIntake() {
        this.power = 0.0;
        stallTimer.reset();
        stallTimerStarted = false;
        m_yellowjacket.setPower(0.0);
    }

    @Override
    public boolean isStalled() {
        boolean powerCommanded = Math.abs(power) > 0.01;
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
        return true;
    }

    @Override
    public boolean isOverCurrent() {
        return m_yellowjacket.isOverCurrent();
    }

    @Override
    public double getVoltage() {
        return m_voltageSensor != null ? m_voltageSensor.getVoltage() : 0.0;
    }

    @Override
    public double getCurrent() {
        return Math.abs(m_yellowjacket.getCurrent(CurrentUnit.AMPS));
    }

    public IntakeLog logging() {
        return new IntakeLog(m_yellowjacket.getVelocity());
    }
}