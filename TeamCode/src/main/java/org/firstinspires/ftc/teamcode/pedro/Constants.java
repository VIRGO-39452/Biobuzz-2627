package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.Constants.BACK_LEFT;
import static org.firstinspires.ftc.teamcode.Constants.BACK_RIGHT;
import static org.firstinspires.ftc.teamcode.Constants.FRONT_LEFT;
import static org.firstinspires.ftc.teamcode.Constants.FRONT_RIGHT;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelIMUConfig;
import com.pedropathing.revhub.localizers.ThreeWheelIMULocalizer;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Logging.DrivetrainCurrentMonitor;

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
        c.leftPodY.set(5.743719478314728);
        c.rightPodY.set(-6.23913133833344);
        c.strafePodX.set(-6.601360788365021);
        c.forwardTicksToInches.set(0.0019214595801676575);
        c.strafeTicksToInches.set(0.0019824880224681976);
        c.turnTicksToRadians.set(0.001954276908822399);
        c.leftEncoderDirection.set(Encoder.FORWARD);
        c.rightEncoderDirection.set(Encoder.FORWARD);
        c.strafeEncoderDirection.set(Encoder.REVERSE);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3);
                Controller secondaryTranslationalForward = Controller.proportional(0.1);
                Controller primaryTranslationalLateral = Controller.proportional(0.3);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
                c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));

                c.headingFeedback.set(Controller.proportional(5.258721785960744));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));

                c.maxAchievableForwardVelocity.set(72.72923108818539);
                c.maxAchievableStrafeVelocity.set(52.34323936525474);
                c.naturalForwardDeceleration.set(85.01144677379789);
                c.naturalStrafeDeceleration.set(104.49787535782846);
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