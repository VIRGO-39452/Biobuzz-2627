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
    private final ElapsedTime faultTimer = new ElapsedTime();
    private final ElapsedTime recoveryTimer = new ElapsedTime();

    private double frontLeftCurrent = 0.0;
    private double frontRightCurrent = 0.0;
    private double backLeftCurrent = 0.0;
    private double backRightCurrent = 0.0;

    private double voltage = 0.0;

    private boolean hasSample = false;
    private boolean faultTiming = false;
    private boolean recoveryTiming = false;

    private boolean limited = false;

    public DrivetrainCurrentMonitor(HardwareMap hardwareMap) {

        frontLeft = hardwareMap.get(DcMotorEx.class, FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT);

        backLeft = hardwareMap.get(DcMotorEx.class, BACK_LEFT);
        backRight = hardwareMap.get(DcMotorEx.class, BACK_RIGHT);

        voltageSensor = hardwareMap.get(
                VoltageSensor.class,
                CONTROL_HUB
        );
    }

    /**
     * Samples current and voltage every 100 milliseconds.
     * Also updates the protection state.
     */
    public void update() {

        if (hasSample &&
                sampleTimer.seconds() < DRIVETRAIN_SAMPLE_INTERVAL_SECONDS) {
            return;
        }

        frontLeftCurrent = Math.abs(
                frontLeft.getCurrent(CurrentUnit.AMPS)
        );

        frontRightCurrent = Math.abs(
                frontRight.getCurrent(CurrentUnit.AMPS)
        );

        backLeftCurrent = Math.abs(
                backLeft.getCurrent(CurrentUnit.AMPS)
        );

        backRightCurrent = Math.abs(
                backRight.getCurrent(CurrentUnit.AMPS)
        );

        voltage = voltageSensor.getVoltage();

        hasSample = true;
        sampleTimer.reset();

        updateProtectionState();
    }

    private void updateProtectionState() {

        boolean voltageFault = voltage < MIN_VOLTAGE;

        boolean currentFault =
                getTotalCurrent() >= DRIVETRAIN_MAX_TOTAL_CURRENT_AMPS;

        // A voltage or current fault starts the protection timer.
        if (voltageFault || currentFault) {

            recoveryTiming = false;

            if (!faultTiming) {
                faultTimer.reset();
                faultTiming = true;
            }

            // Require the fault to persist before limiting power.
            if (faultTimer.seconds() >= BROWNOUT_TIME_SECONDS) {
                limited = true;
            }

            return;
        }

        faultTiming = false;

        // Nothing to recover if protection mode is inactive.
        if (!limited) {
            recoveryTiming = false;
            return;
        }

        // Both voltage and current must recover.
        boolean recovered =
                voltage >= BROWNOUT_RECOVERY_VOLTAGE &&
                        getTotalCurrent() <= DRIVETRAIN_CURRENT_RECOVERY_AMPS;

        if (!recovered) {
            recoveryTiming = false;
            return;
        }

        // Require stable recovery to prevent rapid switching.
        if (!recoveryTiming) {
            recoveryTimer.reset();
            recoveryTiming = true;
        }

        if (recoveryTimer.seconds() >= DRIVETRAIN_RECOVERY_TIME_SECONDS) {
            limited = false;
            recoveryTiming = false;
        }
    }

    public double getPowerScale() {
        return limited ? DRIVETRAIN_LIMIT_POWER : 1.0;
    }

    public boolean isLimited() {
        return limited;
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