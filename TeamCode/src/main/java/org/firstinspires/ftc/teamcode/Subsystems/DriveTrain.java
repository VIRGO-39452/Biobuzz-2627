package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Constants.BACK_LEFT;
import static org.firstinspires.ftc.teamcode.Constants.BACK_RIGHT;
import static org.firstinspires.ftc.teamcode.Constants.CONTROL_HUB;
import static org.firstinspires.ftc.teamcode.Constants.FRONT_LEFT;
import static org.firstinspires.ftc.teamcode.Constants.FRONT_RIGHT;
import static org.firstinspires.ftc.teamcode.Constants.MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.Constants.MIN_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Constants.MAX_CURRENT;
import static org.firstinspires.ftc.teamcode.Constants.BROWNOUT_SHUTOFF_SECONDS;
import static org.firstinspires.ftc.teamcode.Constants.BROWNOUT_TIME_SECONDS;
import static org.firstinspires.ftc.teamcode.Constants.BROWNOUT_RECOVERY_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Constants.STALL_TIME_SECONDS;


import java.lang.Math;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.ElectricalSafeguards;
import org.firstinspires.ftc.teamcode.Logging.DriveTrainLog;

public class DriveTrain implements ElectricalSafeguards {
    private final DcMotorEx m_frontLeft;
    private final DcMotorEx m_frontRight;
    private final DcMotorEx m_backLeft;
    private final DcMotorEx m_backRight;
    private final VoltageSensor m_voltageSensor;
    private final ElapsedTime brownoutTimer = new ElapsedTime();
    private final ElapsedTime brownoutDurationTimer = new ElapsedTime();
    private final ElapsedTime frontRightStallTimer = new ElapsedTime();
    private final ElapsedTime frontLeftStallTimer = new ElapsedTime();
    private final ElapsedTime backRightStallTimer = new ElapsedTime();
    private final ElapsedTime backLeftStallTimer = new ElapsedTime();
    private boolean inBrownoutState = false;
    private boolean brownoutTimerStarted = false;
    private static final double BROWNOUT_POWER_MULTIPLIER = 0.5;

    // TODO fix brownout and stalling code (its not functional right now)
    public DriveTrain(HardwareMap hardwareMap) {
        // to determine voltage
        m_voltageSensor = hardwareMap.get(VoltageSensor.class, CONTROL_HUB);

        // backLeft
        m_backLeft = hardwareMap.get(DcMotorEx.class, BACK_LEFT);
        m_backLeft.setDirection(DcMotorEx.Direction.REVERSE); //this is reversed since the motor would be mounted the other way around?
        m_backLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_backLeft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER); //make it runwithencoder if works

        // backRight
        m_backRight = hardwareMap.get(DcMotorEx.class, BACK_RIGHT);
        m_backRight.setDirection(DcMotorEx.Direction.FORWARD); //this is forward since the motor would be mounted the correct way around
        m_backRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_backRight.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER); //make it runwithencoder if works

        // frontLeft
        m_frontLeft = hardwareMap.get(DcMotorEx.class, FRONT_LEFT);
        m_frontLeft.setDirection(DcMotorEx.Direction.REVERSE); //this is reversed since the motor would be mounted the other way around?
        m_frontLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_frontLeft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER); //make it runwithencoder if works

        // frontRight
        m_frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT);
        m_frontRight.setDirection(DcMotorEx.Direction.FORWARD); //this is reversed since the motor would be mounted the other way around?
        m_frontRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_frontRight.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER); //make it runwithencoder if works
    }

    public void mainDrive(double vertMovementPower,
                          double horizMovementPower,
                          double rotPower) {
        // math equations for the wheel powers
        double fl = vertMovementPower + horizMovementPower + rotPower;
        double fr = vertMovementPower - horizMovementPower - rotPower;
        double bl = vertMovementPower - horizMovementPower + rotPower;
        double br = vertMovementPower + horizMovementPower - rotPower;

        // normalize
        double denom = Math.max(
                Math.abs(vertMovementPower) +
                Math.abs(horizMovementPower) +
                Math.abs(rotPower), 1
        );

        // safeguards

        boolean brownoutDetected = isBrownout();
        boolean stalled = isStalled();

        if (brownoutDetected && brownoutDurationTimer.seconds() >= BROWNOUT_SHUTOFF_SECONDS) {
            stop();
            return;
        }

        if (stalled) {
            stop();
            return;
        }

        double powerMultiplier = brownoutDetected ? BROWNOUT_POWER_MULTIPLIER : 1.0;


        // run motors
        // cut power in half if brownout is detected
        m_frontLeft.setPower((fl / denom) * powerMultiplier);
        m_frontRight.setPower((fr / denom) * powerMultiplier);
        m_backLeft.setPower((bl / denom) * powerMultiplier);
        m_backRight.setPower((br / denom) * powerMultiplier);

    }

    public boolean isMovementFinished() {
        return !m_frontLeft.isBusy() &&
                !m_frontRight.isBusy() &&
                !m_backLeft.isBusy() &&
                !m_backRight.isBusy();
    }

    public void stop() {
        m_frontLeft.setPower(0);
        m_frontRight.setPower(0);
        m_backLeft.setPower(0);
        m_backRight.setPower(0);
    }

    @Override
    public boolean isStalled() {
        // determine whether each motor is stalled individually
        boolean frontRightStalled = stallingCheck(m_frontRight, frontRightStallTimer);
        boolean frontLeftStalled = stallingCheck(m_frontLeft, frontLeftStallTimer);
        boolean backRightStalled = stallingCheck(m_backRight, backRightStallTimer);
        boolean backLeftStalled = stallingCheck(m_backLeft, backLeftStallTimer);

        return frontRightStalled || frontLeftStalled || backRightStalled || backLeftStalled;

    }

    // method to determine individual stalling
    private boolean stallingCheck(DcMotorEx motor, ElapsedTime stallTimer) {
        double velocity = Math.abs(motor.getVelocity());
        double current = Math.abs(motor.getCurrent(CurrentUnit.AMPS));

        boolean powerCommanded = Math.abs(motor.getPower()) > 0.01;
        boolean stallCondition = powerCommanded && current > MAX_CURRENT && velocity < MIN_VELOCITY;

        if (stallCondition) {
            return stallTimer.seconds() >= STALL_TIME_SECONDS;
        } else {
            stallTimer.reset();
            return false;
        }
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
                    return true;
                }

            } else {
                brownoutTimer.reset();
                brownoutTimerStarted = false;
            }

            return false;

        } else {
            // Stay in brownout until voltage recovers above the recovery threshold
            if (voltage >= BROWNOUT_RECOVERY_VOLTAGE) {
                inBrownoutState = false;
                brownoutTimer.reset();
                return false;
            }

            return true;
        }
    }

    @Override
    public boolean isOverCurrent() {

    }

    @Override
    public double getVoltage() {
        return m_voltageSensor.getVoltage();
    }

    @Override
    public double getCurrent() {
        double leftCurrent = Math.abs(m_frontLeft.getCurrent(CurrentUnit.AMPS)) +
                Math.abs(m_backLeft.getCurrent(CurrentUnit.AMPS));
        double rightCurrent = Math.abs(m_frontRight.getCurrent(CurrentUnit.AMPS)) +
                Math.abs(m_backRight.getCurrent(CurrentUnit.AMPS));

        return leftCurrent + rightCurrent;
    }


    public DriveTrainLog logging() {
        double frontLeftPower = m_frontLeft.getPower();
        double frontRightPower = m_frontRight.getPower();
        double backLeftPower = m_backLeft.getPower();
        double backRightPower = m_backRight.getPower();

        return new DriveTrainLog(
                frontLeftPower,
                frontRightPower,
                backLeftPower,
                backRightPower
        );
    }
}

/**
 * move forward
 * @param distance how far the bot needs to go in inches
 */
    /*public void moveForward(double distance) {
        double radius = (WHEEL_DIAMETER / DistanceUnit.mmPerInch) / 2;
        double circumference = 2 * Math.PI * radius;
        double rotations = distance / circumference;
        int targetTicks = (int) Math.round(rotations * 537.7 * 1); // 537.7 pulse/rev

        // reset motors
        m_left.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        m_right.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        m_left.setTargetPosition(targetTicks);
        m_right.setTargetPosition(targetTicks);

        // switch to run to position mode
        m_left.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        m_right.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);

        // drive until wheel reaches target position
        double driveSpeed = 0.6; // TODO adjust speed later
        while (m_left.isBusy() && m_right.isBusy()) {
            arcadeDrive(driveSpeed, 0);
        }

        // stop and restore to regular teleop mode
        stop();
        m_left.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        m_right.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }*/

/**
 * turn angles. positive is clockwise, negative is anticlockwise
 * @param angle in degrees
 */
    /*public void turn(double angle) {
        double turnCircumference = Math.PI * TRACK_WIDTH;
        double wheelDistance = turnCircumference * (angle / 360.0);

        double wheelCircumference = Math.PI * (WHEEL_DIAMETER / DistanceUnit.mmPerInch);
        double rotations = wheelDistance / wheelCircumference;
        int targetTicks = (int) Math.round(rotations * 537.7 * 1);

        m_left.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        m_right.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        m_left.setTargetPosition(targetTicks);
        m_right.setTargetPosition(-targetTicks);
        m_left.setTargetPositionTolerance(15);
        m_right.setTargetPositionTolerance(15);

        m_left.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        m_right.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);

        double turnSpeed = 0.5;
        while (!isMovementFinished()) {
            arcadeDrive(0, turnSpeed);
        }

        stop();
        m_left.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        m_right.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }*/

//    //check documentation for how this drive works
//    public void arcadeDrive(double forward, double turn) {
//
//        double leftPower = forward + turn;
//        double rightPower = forward - turn;
//
//        if (isStalled()) {
//            m_backLeft.setPower(0.0);
//            m_backRight.setPower(0.0);
//            m_frontLeft.setPower(0.0);
//            m_frontRight.setPower(0.0);
//            return;
//        }
//
//        if (isBrownout()) {
//            if (brownoutDurationTimer.seconds() >= BROWNOUT_SHUTOFF_SECONDS) {
//                stop();
//                return;
//            } else {
//                leftPower *= 0.5;
//                rightPower *= 0.5;
//            }
//        }
//
//        double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));
//
//        if (max > 1.0) {
//            leftPower /= max;
//            rightPower /= max;
//        }
//
//        m_left.setPower(leftPower);
//        m_right.setPower(rightPower);
//
//    }
