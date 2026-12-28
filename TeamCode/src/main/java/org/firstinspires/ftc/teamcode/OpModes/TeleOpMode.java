package org.firstinspires.ftc.teamcode.OpModes;

import static org.firstinspires.ftc.teamcode.Utility.Constants.TARGET_TPS;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Utility.OpModeStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utility.DrivetrainCurrentMonitor;
import org.firstinspires.ftc.teamcode.Utility.Utils;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@TeleOp(name = "Main TeleOp")
public class TeleOpMode extends OpMode {

    private Follower follower;
    private Robot robot;

    private DrivetrainCurrentMonitor driveCurrentMonitor;

    private List<LynxModule> lynxModules;

    private boolean indexerFeeding = false;

    private final ElapsedTime shooterReadyTimer = new ElapsedTime();

    private boolean shooterWasReady = false;
    private boolean shooterStable = false;

    @Override
    public void init() {

        robot = new Robot(hardwareMap);

        follower = Constants.create(
                hardwareMap
        );

        driveCurrentMonitor = new DrivetrainCurrentMonitor(hardwareMap);

        lynxModules = hardwareMap.getAll(LynxModule.class);

        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
        }

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("TeleOp initialized");
        telemetry.addLine("Pedro Pathing initialized");
        telemetry.addLine("Field-centric mode enabled");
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

        // Clear the cached bulk data once per loop.
        for (LynxModule module : lynxModules) {
            module.clearBulkCache();
        }

        // Update drivetrain current readings.
        // This does not use drivetrain encoder data.
        driveCurrentMonitor.update();

        double driveForward = -gamepad1.left_stick_y;
        double strafeBtn = gamepad1.left_stick_x;
        double driveTurn = gamepad1.right_stick_x * 0.75;

        boolean intakeIsReversed = gamepad2.left_bumper;
        float intakeTrigger = gamepad2.left_trigger;

        float shooterIndexerKey = gamepad2.right_trigger;

        double shooterTargetRPM =
                shooterIndexerKey * Utils.calculateActualRPM(TARGET_TPS);

        boolean shooterIndexerTurbo = gamepad2.right_bumper;

        double indexerPower = 1;

        boolean driveSetSpeed = gamepad1.dpad_up;
        boolean driveReverseSetSpeed = gamepad1.dpad_down;

        boolean reverseShooter = gamepad2.b;
        boolean reverseIndexer = gamepad2.x;

        double turboTargetRPM =
                Utils.calculateActualRPM(TARGET_TPS);

        float driveBackwardTrigger = gamepad1.left_trigger;
        float driveForwardTrigger = gamepad1.right_trigger;

        boolean turnLeftBumper = gamepad1.left_bumper;
        boolean turnRightBumper = gamepad1.right_bumper;

        double drive = 0;
        double strafe = 0;
        double turn = 0;

        boolean analogMode =
                Math.abs(driveForward) > 0.1
                        || Math.abs(driveTurn) > 0.1
                        || Math.abs(strafeBtn) > 0.1;

        if (analogMode) {

            drive = Math.abs(driveForward) <= 0.1
                    ? 0
                    : driveForward;

            turn = Math.abs(driveTurn) <= 0.1
                    ? 0
                    : driveTurn;

            strafe = Math.abs(strafeBtn) <= 0.1
                    ? 0
                    : strafeBtn;

        } else {

            double triggerDrive =
                    driveForwardTrigger - driveBackwardTrigger;

            drive = Math.abs(triggerDrive) <= 0.05
                    ? 0
                    : triggerDrive;

            if (driveSetSpeed) {
                drive = 0.75;
            } else if (driveReverseSetSpeed) {
                drive = -0.75;
            }

            if (turnLeftBumper) {
                turn -= 0.25;
            }

            if (turnRightBumper) {
                turn += 0.25;
            }
        }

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

            double currentLeftIndexerPower =
                    robot.indexer.logging().getLeftPower();

            double currentRightIndexerPower =
                    robot.indexer.logging().getRightPower();

            telemetry.addData(
                    "Indexer Left Power:",
                    currentLeftIndexerPower
            );

            telemetry.addData(
                    "Indexer Right Power:",
                    currentRightIndexerPower
            );

            telemetry.addData(
                    "Indexer Reversed (unexpected)?:",
                    currentLeftIndexerPower > 0
            );

            telemetry.addData("Shooter Power:", realPower);

            telemetry.addData(
                    "Reversed (unexpected)?:",
                    realPower > 0
            );

            telemetry.addData("Target TPS:", 1250.0);

            telemetry.addData(
                    "Actual TPS:",
                    robot.shooter.logging().getSpeed()
            );

            telemetry.addData(
                    "RPM Error:",
                    turboTargetRPM - actualRPM
            );

            telemetry.addData(
                    "Ready to Feed:",
                    indexerFeeding
            );

        } else if (shooterIndexerKey > deadzone) {

            robot.shooter.runShooter(shooterTargetRPM);

            double currentTPS =
                    robot.shooter.logging().getSpeed();

            double actualRPM = Math.abs(
                    Utils.calculateActualRPM(currentTPS)
            );

            double tpsError =
                    Math.abs(TARGET_TPS) - Math.abs(currentTPS);

            boolean withinTolerance =
                    Math.abs(tpsError) <= 8.0;

            telemetry.addData(
                    "Within tolerance:",
                    withinTolerance
            );

            telemetry.addData("Current TPS:", currentTPS);
            telemetry.addData("Error:", tpsError);

            if (withinTolerance) {

                if (!shooterWasReady) {
                    shooterReadyTimer.reset();
                    shooterWasReady = true;
                }

                shooterStable =
                        shooterReadyTimer.seconds() >= 1.5;

            } else {

                shooterWasReady = false;
                shooterStable = false;
            }

            indexerFeeding =
                    Utils.isReadyToFeed(
                            shooterTargetRPM,
                            actualRPM,
                            indexerFeeding
                    ) && shooterStable;

            if (indexerFeeding) {

                robot.indexer.startIndexer(
                        indexerPower,
                        indexerPower,
                        indexerPower
                );

            } else {

                robot.indexer.stop();
            }

            telemetry.addData("Target RPM:", shooterTargetRPM);
            telemetry.addData("Actual RPM:", actualRPM);

            telemetry.addData(
                    "RPM Error:",
                    shooterTargetRPM - actualRPM
            );

            telemetry.addData("Stable:", shooterStable);
            telemetry.addData("Ready to Feed:", indexerFeeding);

            telemetry.addData(
                    "Shooter Voltage:",
                    robot.shooter.getVoltage()
            );

            telemetry.addData(
                    "Shooter Current:",
                    robot.shooter.getCurrent()
            );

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
                        -1 * Utils.calculateActualRPM(1250)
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

            telemetry.addData(
                    "Retries:",
                    robot.shooter.numRetries
            );

            if (robot.shooter.numRetries == 2) {
                telemetry.addLine(
                        "Shooter has hit max retries, STOP the Shooter"
                );
            }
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