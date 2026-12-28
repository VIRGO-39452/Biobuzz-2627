package org.firstinspires.ftc.teamcode.OpModes;

import static org.firstinspires.ftc.teamcode.Utility.Constants.TARGET_TPS;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Utility.OpModeStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utility.DrivetrainCurrentMonitor;
import org.firstinspires.ftc.teamcode.Utility.Utils;

import java.util.List;

@TeleOp(name = "Main TeleOp - One Controller")
public class TeleOpModeOneController extends OpMode {

    private Follower follower;
    private Robot robot;

    private DrivetrainCurrentMonitor driveCurrentMonitor;

    private List<LynxModule> lynxModules;

    private boolean indexerFeeding = false;

    @Override
    public void init() {

        robot = new Robot(hardwareMap);

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(
                hardwareMap
        );

        driveCurrentMonitor = new DrivetrainCurrentMonitor(hardwareMap);

        lynxModules = hardwareMap.getAll(LynxModule.class);

        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
        }

        telemetry.addLine("TeleOp initialized");
        telemetry.addLine("Pedro Pathing initialized");
        telemetry.addLine("Drivetrain current monitoring enabled");

        telemetry.update();
    }

    @Override
    public void start() {

        if (OpModeStorage.hasAutoEndPose) {
            follower.setPose(OpModeStorage.autoEndPose);
        } else {
            follower.setPose(new Pose(32.3173, 8.5265, 0));
        }

        follower.update();
    }

    @Override
    public void loop() {

        // Clear cached bulk data once per loop.
        for (LynxModule module : lynxModules) {
            module.clearBulkCache();
        }

        // Read drivetrain current without using motor encoder data.
        driveCurrentMonitor.update();

        double driveForward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x * 0.75;

        boolean intakeIsReversed = gamepad1.left_bumper;
        float intakeTrigger = gamepad1.left_trigger;

        float shooterIndexerKey = gamepad1.right_trigger;

        double shooterTargetRPM =
                shooterIndexerKey * Utils.calculateActualRPM(TARGET_TPS);

        boolean shooterIndexerTurbo = gamepad1.right_bumper;

        double indexerPower = 1;

        boolean driveSetSpeed = gamepad1.dpad_up;
        boolean driveReverseSetSpeed = gamepad1.dpad_down;

        boolean reverseShooter = gamepad1.x;
        boolean reverseIndexer = gamepad1.a;

        double turboTargetRPM =
                Utils.calculateActualRPM(1250.0);

        double drive = 0;

        boolean analogMode =
                Math.abs(driveForward) > 0.1
                        || Math.abs(strafe) > 0.1
                        || Math.abs(turn) > 0.1;

        if (analogMode) {

            drive = Math.abs(driveForward) <= 0.1
                    ? 0
                    : driveForward;

            strafe = Math.abs(strafe) <= 0.1
                    ? 0
                    : strafe;

            turn = Math.abs(turn) <= 0.1
                    ? 0
                    : turn;

        } else {

            if (driveSetSpeed) {
                drive = 0.75;
            } else if (driveReverseSetSpeed) {
                drive = -0.75;
            }

            strafe = 0;
            turn = 0;
        }

        drive = Math.max(-1, Math.min(1, drive));
        strafe = Math.max(-1, Math.min(1, strafe));
        turn = Math.max(-1, Math.min(1, turn));

        double driverFieldOffset = -Math.PI / 2;

        DrivePowers powers = ManualDrive.fieldCentric(
                drive,
                strafe,
                turn,
                follower.pose().heading() + driverFieldOffset
        );

        follower.manual(powers);
        follower.update();

        Pose currentPose = follower.pose();

        telemetry.addData("Pedro X", currentPose.x());
        telemetry.addData("Pedro Y", currentPose.y());

        telemetry.addData(
                "Pedro Heading (degrees)",
                Math.toDegrees(currentPose.heading())
        );

        telemetry.addData(
                "Driving Mode:",
                analogMode ? "Analog" : "Buttons"
        );

        telemetry.addData("Forward:", drive);
        telemetry.addData("Strafe:", strafe);
        telemetry.addData("Turn:", turn);

        // Intake controls.
        float deadzone = 0.05f;

        if (intakeIsReversed) {

            robot.intake.runIntake(1);

        } else if (intakeTrigger > deadzone) {

            robot.intake.runIntake(-intakeTrigger);

        } else {

            robot.intake.stopIntake();
        }

        // Shooter and indexer controls.
        if (shooterIndexerTurbo) {

            robot.shooter.runShooter(
                    Utils.calculateActualRPM(1250.0)
            );

            robot.indexer.startIndexer(
                    indexerPower,
                    indexerPower,
                    indexerPower
            );

            double realPower =
                    robot.shooter.logging().getPower();

            double actualRPM = Math.abs(
                    Utils.calculateActualRPM(
                            robot.shooter.logging().getSpeed()
                    )
            );

            telemetry.addData(
                    "Indexer Left Power:",
                    robot.indexer.logging().getLeftPower()
            );

            telemetry.addData(
                    "Indexer Right Power:",
                    robot.indexer.logging().getRightPower()
            );

            telemetry.addData("Shooter Power:", realPower);
            telemetry.addData("Target RPM:", turboTargetRPM);
            telemetry.addData("Actual RPM:", actualRPM);

            telemetry.addData(
                    "RPM Error:",
                    turboTargetRPM - actualRPM
            );

            telemetry.addData("Ready to Feed:", indexerFeeding);

        } else if (shooterIndexerKey > deadzone) {

            robot.shooter.runShooter(shooterTargetRPM);

            double realPower =
                    robot.shooter.logging().getPower();

            double actualRPM = Math.abs(
                    Utils.calculateActualRPM(
                            robot.shooter.logging().getSpeed()
                    )
            );

            indexerFeeding = Utils.isReadyToFeed(
                    shooterTargetRPM,
                    actualRPM,
                    indexerFeeding
            );

            telemetry.addData("Shooter Power:", realPower);
            telemetry.addData("Target RPM:", shooterTargetRPM);
            telemetry.addData("Actual RPM:", actualRPM);

            telemetry.addData(
                    "RPM Error:",
                    shooterTargetRPM - actualRPM
            );

            telemetry.addData("Ready to Feed:", indexerFeeding);

            telemetry.addData(
                    "Shooter Voltage:",
                    robot.shooter.getVoltage()
            );

            telemetry.addData(
                    "Shooter Current:",
                    robot.shooter.getCurrent()
            );

            if (indexerFeeding) {

                robot.indexer.startIndexer(
                        indexerPower,
                        indexerPower,
                        indexerPower
                );

                telemetry.addData(
                        "Left Indexer Power:",
                        robot.indexer.logging().getLeftPower()
                );

                telemetry.addData(
                        "Right Indexer Power:",
                        robot.indexer.logging().getRightPower()
                );

            } else {

                robot.indexer.stop();
            }

        } else if (reverseIndexer || reverseShooter) {

            indexerFeeding = false;

            if (reverseIndexer) {

                robot.indexer.startIndexer(
                        indexerPower,
                        indexerPower,
                        indexerPower
                );

            } else {

                robot.indexer.stop();
            }

            if (reverseShooter) {

                robot.shooter.runShooter(
                        -Utils.calculateActualRPM(1250)
                );

            } else {

                robot.shooter.stopShooter();
            }

        } else {

            indexerFeeding = false;

            robot.shooter.stopShooter();
            robot.indexer.stop();
        }

        // Shooter safeguards.
        if (robot.shooter.isBrownout()) {

            telemetry.addLine(
                    "Motor is experiencing brownout in Shooter"
            );

            telemetry.addData(
                    "Current:",
                    robot.shooter.getCurrent()
            );

            telemetry.addData(
                    "Voltage:",
                    robot.shooter.getVoltage()
            );

        } else if (robot.shooter.isStalled()) {

            telemetry.addLine(
                    "Motor is stalling in Shooter"
            );

            telemetry.addData(
                    "Current:",
                    robot.shooter.getCurrent()
            );

            telemetry.addData(
                    "Voltage:",
                    robot.shooter.getVoltage()
            );
        }

        // Drivetrain current telemetry.
        addDriveCurrentTelemetry();

        telemetry.update();
    }

    private void addDriveCurrentTelemetry() {

        telemetry.addLine("--- DRIVETRAIN CURRENT ---");

        telemetry.addData(
                "Front Left (A)",
                "%.2f",
                driveCurrentMonitor.getFrontLeftCurrent()
        );

        telemetry.addData(
                "Front Right (A)",
                "%.2f",
                driveCurrentMonitor.getFrontRightCurrent()
        );

        telemetry.addData(
                "Back Left (A)",
                "%.2f",
                driveCurrentMonitor.getBackLeftCurrent()
        );

        telemetry.addData(
                "Back Right (A)",
                "%.2f",
                driveCurrentMonitor.getBackRightCurrent()
        );

        telemetry.addData(
                "Total Drive Current (A)",
                "%.2f",
                driveCurrentMonitor.getTotalCurrent()
        );
    }

    @Override
    public void stop() {

        follower.stop();

        robot.shooter.stopShooter();
        robot.indexer.stop();
        robot.intake.stopIntake();
    }
}