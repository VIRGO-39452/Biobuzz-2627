package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

// All numbers/directions are subject to tuning via Pedro's tuner procedures.
public class Constants {
    // Replace with exact RC config names (port 2 can have no motor attached)
    public static final String LEFT_ODOMETER_NAME = "d_fr";
    public static final String RIGHT_ODOMETER_NAME = "d_br";
    public static final String STRAFE_ODOMETER_NAME = "o_p";
    public static final String IMU_NAME = "imu";

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("d_fl");
        c.frontRightName.set("d_fr");
        c.backLeftName.set("d_bl");
        c.backRightName.set("d_br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("d_fr");
        c.rightEncoderName.set("d_br");
        c.strafeEncoderName.set("o_p");
        c.leftPodY.set(5.9721044469649796);
        c.rightPodY.set(-6.338932194692973);
        c.strafePodX.set(-6.594582387054102);
        c.forwardTicksToInches.set(0.0019466610766814532);
        c.strafeTicksToInches.set(0.0019568620629674726);
        c.turnTicksToRadians.set(0.0019698114172248867);
        c.leftEncoderDirection.set(Encoder.FORWARD);
        c.rightEncoderDirection.set(Encoder.FORWARD);
        c.strafeEncoderDirection.set(Encoder.REVERSE);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(2.1230572306197897);
                Controller secondaryTranslationalForward = Controller.proportional(0.7844129175800147);
                Controller primaryTranslationalLateral = Controller.proportional(2.4033329094622666);
                Controller secondaryTranslationalLateral = Controller.proportional(0.8879672918082427);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01929659751933551));
                c.brake.set(Controller.proportionalFeedforward(0.016402107891435185));

                c.headingFeedback.set(Controller.proportional(2.6565024583938124));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05495066661426619, 0.001019984299813935));

                c.linearBrakeCoefficients.set(Matrix.diag(0.05270703664710109, 0.06212557959098493));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001520972773857242, 8.903780383215347E-4));

                c.maxAchievableForwardVelocity.set(55.50475755093449);
                c.maxAchievableStrafeVelocity.set(45.070767339494665);
                c.naturalForwardDeceleration.set(38.414581824277064);
                c.naturalStrafeDeceleration.set(112.21148406169236);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

//    public static Follower create(HardwareMap h) {
//
//        DrivetrainCurrentMonitor currentMonitor =
//                new DrivetrainCurrentMonitor(h);
//
//        PowerLimitedMecanum drivetrain =
//                new PowerLimitedMecanum(
//                        h,
//                        drivetrainConfig,
//                        currentMonitor
//                );
//
//        return new Follower(
//                new ThreeWheelLocalizer(h, localizerConfig),
//                drivetrain,
//                new Foresight(foresightConfig)
//        );
//    }
}