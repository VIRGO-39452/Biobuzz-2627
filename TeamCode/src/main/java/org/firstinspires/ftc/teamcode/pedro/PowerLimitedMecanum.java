package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.revhub.drivetrains.MecanumConfig;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Logging.DrivetrainCurrentMonitor;

import java.util.HashMap;
import java.util.Map;

public class PowerLimitedMecanum implements Drivetrain {

    private static final int FL = 0;
    private static final int FR = 1;
    private static final int BL = 2;
    private static final int BR = 3;

    private final MecanumConfig config;
    private final DrivetrainCurrentMonitor currentMonitor;

    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;

    private final DcMotorEx[] motors = new DcMotorEx[4];

    private final double[] wheelPowers = new double[4];
    private final double[] lastMotorPowers = {
            Double.NaN,
            Double.NaN,
            Double.NaN,
            Double.NaN
    };

    private final double powerThreshold;

    private double lastForward = 0.0;
    private double lastStrafe = 0.0;
    private double lastTurn = 0.0;

    private double normalizationScale = 1.0;
    private double limiterScale = 1.0;

    private DcMotor.ZeroPowerBehavior currentZeroPowerBehavior = null;

    public PowerLimitedMecanum(
            HardwareMap hardwareMap,
            MecanumConfig config,
            DrivetrainCurrentMonitor currentMonitor
    ) {

        this.config = config;
        this.currentMonitor = currentMonitor;

        powerThreshold = config.powerThreshold.get();

        frontLeft = hardwareMap.get(
                DcMotorEx.class,
                config.frontLeftName.get()
        );

        frontRight = hardwareMap.get(
                DcMotorEx.class,
                config.frontRightName.get()
        );

        backLeft = hardwareMap.get(
                DcMotorEx.class,
                config.backLeftName.get()
        );

        backRight = hardwareMap.get(
                DcMotorEx.class,
                config.backRightName.get()
        );

        motors[FL] = frontLeft;
        motors[FR] = frontRight;
        motors[BL] = backLeft;
        motors[BR] = backRight;

        frontLeft.setDirection(config.frontLeftDirection.get());
        frontRight.setDirection(config.frontRightDirection.get());

        backLeft.setDirection(config.backLeftDirection.get());
        backRight.setDirection(config.backRightDirection.get());

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {

        if (manual && config.manualBrakeMode.get()) {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } else {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Update current and voltage protection before writing motor powers.
        currentMonitor.update();

        lastForward = powers.forward();
        lastStrafe = powers.strafe();
        lastTurn = powers.turn();

        // Calculate the four unnormalized mecanum wheel powers.
        double fl = lastForward - lastStrafe - lastTurn;
        double fr = lastForward + lastStrafe + lastTurn;
        double bl = lastForward + lastStrafe - lastTurn;
        double br = lastForward - lastStrafe + lastTurn;

        double maxPower = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                )
        );

        // Normalize exactly as a normal mecanum drivetrain would.
        normalizationScale = 1.0 / maxPower;

        // Read the protection scale: either 1.0 or 0.25.
        double newLimiterScale = currentMonitor.getPowerScale();

        boolean limiterChanged =
                Math.abs(newLimiterScale - limiterScale) > 0.000001;

        limiterScale = newLimiterScale;

        wheelPowers[FL] = (fl / maxPower) * limiterScale;
        wheelPowers[FR] = (fr / maxPower) * limiterScale;
        wheelPowers[BL] = (bl / maxPower) * limiterScale;
        wheelPowers[BR] = (br / maxPower) * limiterScale;

        // Write the final motor powers.
        // Force writes when the protection scale changes.
        setMotorPower(FL, wheelPowers[FL], limiterChanged);
        setMotorPower(FR, wheelPowers[FR], limiterChanged);
        setMotorPower(BL, wheelPowers[BL], limiterChanged);
        setMotorPower(BR, wheelPowers[BR], limiterChanged);
    }

    private void setMotorPower(int index, double power, boolean force) {

        double previousPower = lastMotorPowers[index];

        boolean shouldWrite =
                force ||
                        Double.isNaN(previousPower) ||
                        Math.abs(power - previousPower) >= powerThreshold ||
                        Math.signum(power) != Math.signum(previousPower);

        if (shouldWrite) {
            motors[index].setPower(power);
            lastMotorPowers[index] = power;
        }
    }

    private void setZeroPowerBehavior(
            DcMotor.ZeroPowerBehavior behavior
    ) {

        if (currentZeroPowerBehavior == behavior) {
            return;
        }

        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(behavior);
        }

        currentZeroPowerBehavior = behavior;
    }

    // Keep the no-argument version for compatibility.
    public void stop() {
        stop(config.manualBrakeMode.get());
    }

    // Required by Pedro Pathing's Drivetrain interface.
    @Override
    public void stop(boolean brake) {

        if (brake) {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } else {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Force all four motors to zero.
        setMotorPower(FL, 0.0, true);
        setMotorPower(FR, 0.0, true);
        setMotorPower(BL, 0.0, true);
        setMotorPower(BR, 0.0, true);

        lastForward = 0.0;
        lastStrafe = 0.0;
        lastTurn = 0.0;

        wheelPowers[FL] = 0.0;
        wheelPowers[FR] = 0.0;
        wheelPowers[BL] = 0.0;
        wheelPowers[BR] = 0.0;
    }

    @Override
    public Map<String, Object> debug() {

        Map<String, Object> map = new HashMap<>();

        map.put("forward", lastForward);
        map.put("strafe", lastStrafe);
        map.put("turn", lastTurn);

        map.put("powerScale", normalizationScale * limiterScale);

        map.put("leftFrontWheelPower", wheelPowers[FL]);
        map.put("rightFrontWheelPower", wheelPowers[FR]);
        map.put("leftBackWheelPower", wheelPowers[BL]);
        map.put("rightBackWheelPower", wheelPowers[BR]);

        map.put("currentLimited", currentMonitor.isLimited());
        map.put("totalCurrent", currentMonitor.getTotalCurrent());
        map.put("voltage", currentMonitor.getVoltage());

        return map;
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {

        double lambda = 1.0;

        double[] currentPowers = computeWheelPowers(current);
        double[] deltaPowers = computeWheelPowers(delta);

        for (int i = 0; i < 4; i++) {

            double a = currentPowers[i];
            double b = deltaPowers[i];

            if (Math.abs(b) < 1e-9) {
                continue;
            }

            double t1 = (1.0 - a) / b;
            double t2 = (-1.0 - a) / b;

            if (t1 >= 0.0 && t1 < lambda) {
                lambda = t1;
            }

            if (t2 >= 0.0 && t2 < lambda) {
                lambda = t2;
            }
        }

        return Math.max(0.0, Math.min(1.0, lambda));
    }

    private double[] computeWheelPowers(DrivePowers powers) {

        double forward = powers.forward();
        double strafe = powers.strafe();
        double turn = powers.turn();

        return new double[] {
                forward - strafe - turn,
                forward + strafe + turn,
                forward + strafe - turn,
                forward - strafe + turn
        };
    }

    @Override
    public double interpolateVelocity(
            double xRadius,
            double yRadius,
            double theta
    ) {

        return 1.0 / (
                Math.abs(Math.cos(theta)) / xRadius +
                        Math.abs(Math.sin(theta)) / yRadius
        );
    }
}