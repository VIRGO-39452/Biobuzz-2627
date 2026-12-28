package org.firstinspires.ftc.teamcode.Utility;

import static org.firstinspires.ftc.teamcode.Utility.Constants.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class DrivetrainCurrentMonitor {

    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;

    private final VoltageSensor voltageSensor;

    private final ElapsedTime sampleTimer = new ElapsedTime();
    private final ElapsedTime voltageFaultTimer = new ElapsedTime();
    private final ElapsedTime currentFaultTimer = new ElapsedTime();
    private final ElapsedTime voltageRecoveryTimer = new ElapsedTime();
    private final ElapsedTime currentRecoveryTimer = new ElapsedTime();

    private double frontLeftCurrent = 0.0;
    private double frontRightCurrent = 0.0;
    private double backLeftCurrent = 0.0;
    private double backRightCurrent = 0.0;

    private double voltage = 0.0;

    private boolean hasSample = false;

    private boolean voltageFaultTiming = false;
    private boolean currentFaultTiming = false;
    private boolean voltageRecoveryTiming = false;
    private boolean currentRecoveryTiming = false;

    private boolean voltageLimited = false;
    private boolean currentLimited = false;

    public DrivetrainCurrentMonitor(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotorEx.class, BACK_LEFT);
        backRight = hardwareMap.get(DcMotorEx.class, BACK_RIGHT);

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

    /**
     * Samples current and voltage at DRIVETRAIN_SAMPLE_INTERVAL_SECONDS
     * and updates independent voltage and current protection states.
     */
    public void update() {
        if (hasSample && sampleTimer.seconds() < DRIVETRAIN_SAMPLE_INTERVAL_SECONDS) {
            return;
        }

        frontLeftCurrent = Math.abs(frontLeft.getCurrent(CurrentUnit.AMPS));
        frontRightCurrent = Math.abs(frontRight.getCurrent(CurrentUnit.AMPS));
        backLeftCurrent = Math.abs(backLeft.getCurrent(CurrentUnit.AMPS));
        backRightCurrent = Math.abs(backRight.getCurrent(CurrentUnit.AMPS));
        voltage = voltageSensor != null ? voltageSensor.getVoltage() : 0.0;

        hasSample = true;
        sampleTimer.reset();

        updateVoltageState();
        updateCurrentState();
    }

    private void updateVoltageState() {
        if (voltageSensor == null) {
            voltageLimited = false;
            voltageFaultTiming = false;
            voltageRecoveryTiming = false;
            return;
        }

        if (voltage < MIN_VOLTAGE) {
            voltageRecoveryTiming = false;
            if (!voltageFaultTiming) {
                voltageFaultTimer.reset();
                voltageFaultTiming = true;
            }
            if (voltageFaultTimer.seconds() >= BROWNOUT_TIME_SECONDS) {
                voltageLimited = true;
            }
            return;
        }

        voltageFaultTiming = false;

        if (!voltageLimited) {
            voltageRecoveryTiming = false;
            return;
        }

        if (voltage < BROWNOUT_RECOVERY_VOLTAGE) {
            voltageRecoveryTiming = false;
            return;
        }

        if (!voltageRecoveryTiming) {
            voltageRecoveryTimer.reset();
            voltageRecoveryTiming = true;
        }

        if (voltageRecoveryTimer.seconds() >= DRIVETRAIN_RECOVERY_TIME_SECONDS) {
            voltageLimited = false;
            voltageRecoveryTiming = false;
        }
    }

    private void updateCurrentState() {
        double totalCurrent = getTotalCurrent();

        if (totalCurrent >= DRIVETRAIN_MAX_TOTAL_CURRENT_AMPS) {
            currentRecoveryTiming = false;
            if (!currentFaultTiming) {
                currentFaultTimer.reset();
                currentFaultTiming = true;
            }
            if (currentFaultTimer.seconds() >= BROWNOUT_TIME_SECONDS) {
                currentLimited = true;
            }
            return;
        }

        currentFaultTiming = false;

        if (!currentLimited) {
            currentRecoveryTiming = false;
            return;
        }

        if (totalCurrent > DRIVETRAIN_CURRENT_RECOVERY_AMPS) {
            currentRecoveryTiming = false;
            return;
        }

        if (!currentRecoveryTiming) {
            currentRecoveryTimer.reset();
            currentRecoveryTiming = true;
        }

        if (currentRecoveryTimer.seconds() >= DRIVETRAIN_RECOVERY_TIME_SECONDS) {
            currentLimited = false;
            currentRecoveryTiming = false;
        }
    }

    public void reset() {
        hasSample = false;
        voltageFaultTiming = false;
        currentFaultTiming = false;
        voltageRecoveryTiming = false;
        currentRecoveryTiming = false;
        voltageLimited = false;
        currentLimited = false;
        sampleTimer.reset();
        voltageFaultTimer.reset();
        currentFaultTimer.reset();
        voltageRecoveryTimer.reset();
        currentRecoveryTimer.reset();
    }

    public double getPowerScale() {
        return isLimited() ? DRIVETRAIN_LIMIT_POWER : 1.0;
    }

    public boolean isLimited() {
        return voltageLimited || currentLimited;
    }

    public boolean isVoltageLimited() {
        return voltageLimited;
    }

    public boolean isCurrentLimited() {
        return currentLimited;
    }

    public double getVoltage() {
        return voltage;
    }

    public double getFrontLeftCurrent() {
        return frontLeftCurrent;
    }

    public double getFrontRightCurrent() {
        return frontRightCurrent;
    }

    public double getBackLeftCurrent() {
        return backLeftCurrent;
    }

    public double getBackRightCurrent() {
        return backRightCurrent;
    }

    public double getTotalCurrent() {
        return frontLeftCurrent
                + frontRightCurrent
                + backLeftCurrent
                + backRightCurrent;
    }
}