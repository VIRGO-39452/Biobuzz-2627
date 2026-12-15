
package org.firstinspires.ftc.teamcode.OpModes;

import static org.firstinspires.ftc.teamcode.Constants.TARGET_TPS;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utils;

@TeleOp(name = "Main TeleOp - One Controller")
public class TeleOpModeOneController extends OpMode {

    private Robot robot;
    private boolean indexerFeeding = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);

        telemetry.addLine("TeleOp initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        double driveForward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x * 0.75;

        boolean intakeIsReversed = gamepad1.left_bumper;
        float intakeTrigger = gamepad1.left_trigger;

        float shooterIndexerKey = gamepad1.right_trigger;
        double shooterTargetRPM =
                (double) shooterIndexerKey * Utils.calculateActualRPM(TARGET_TPS);

        boolean shooterIndexerTurbo = gamepad1.right_bumper;

        double indexerPower = 1;

        boolean driveSetSpeed = gamepad1.dpad_up;
        boolean driveReverseSetSpeed = gamepad1.dpad_down;

        boolean reverseShooter = gamepad1.x;
        boolean reverseIndexer = gamepad1.a;

        double turboTargetRPM = Utils.calculateActualRPM(1250.0);

        boolean armButtonPressed = gamepad1.dpad_left;
        boolean armButtonReversed = gamepad1.dpad_right;

        double drive = 0;

        boolean analogMode =
                Math.abs(driveForward) > 0.1 ||
                        Math.abs(strafe) > 0.1 ||
                        Math.abs(turn) > 0.1;

        if (analogMode) {
            drive = Math.abs(driveForward) <= 0.1 ? 0 : driveForward;
            strafe = Math.abs(strafe) <= 0.1 ? 0 : strafe;
            turn = Math.abs(turn) <= 0.1 ? 0 : turn;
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

        robot.drive.mainDrive(drive, strafe, turn);

        telemetry.addData("Driving Mode:", analogMode ? "Analog" : "Buttons");
        telemetry.addData("Forward:", drive);
        telemetry.addData("Strafe:", strafe);
        telemetry.addData("Turn:", turn);

        float deadzone = 0.05f;

        if (intakeIsReversed) {
            robot.intake.runIntake(1);
        } else if (intakeTrigger > deadzone) {
            robot.intake.runIntake(-intakeTrigger);
        } else {
            robot.intake.stopIntake();
        }

        if (shooterIndexerTurbo) {
            robot.shooter.runShooter(Utils.calculateActualRPM(1250.0));
            robot.indexer.startIndexer(indexerPower, indexerPower);

            double realPower = robot.shooter.logging().getPower();

            double actualRPM = Math.abs(
                    Utils.calculateActualRPM(robot.shooter.logging().getSpeed())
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
            telemetry.addData("RPM Error:", turboTargetRPM - actualRPM);
            telemetry.addData("Ready to Feed:", indexerFeeding);

        } else if (shooterIndexerKey > deadzone) {
            robot.shooter.runShooter(shooterTargetRPM);

            double realPower = robot.shooter.logging().getPower();

            double actualRPM = Math.abs(
                    Utils.calculateActualRPM(robot.shooter.logging().getSpeed())
            );

            indexerFeeding = Utils.isReadyToFeed(
                    shooterTargetRPM,
                    actualRPM,
                    indexerFeeding
            );

            telemetry.addData("Shooter Power:", realPower);
            telemetry.addData("Target RPM:", shooterTargetRPM);
            telemetry.addData("Actual RPM:", actualRPM);
            telemetry.addData("RPM Error:", shooterTargetRPM - actualRPM);
            telemetry.addData("Ready to Feed:", indexerFeeding);
            telemetry.addData("Shooter Voltage:", robot.shooter.getVoltage());
            telemetry.addData("Shooter Current:", robot.shooter.getCurrent());

            if (indexerFeeding) {
                robot.indexer.startIndexer(indexerPower, indexerPower);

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
                robot.indexer.startIndexer(indexerPower, indexerPower);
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

        if (robot.shooter.isBrownout()) {
            telemetry.addLine("Motor is experiencing brownout in Shooter");
            telemetry.addData("Current:", robot.shooter.getCurrent());
            telemetry.addData("Voltage:", robot.shooter.getVoltage());

        } else if (robot.shooter.isStalled()) {
            telemetry.addLine("Motor is stalling in Shooter");
            telemetry.addData("Current:", robot.shooter.getCurrent());
            telemetry.addData("Voltage:", robot.shooter.getVoltage());
        }

        if (robot.drive.isStalled()) {
            telemetry.addLine("Motor is experiencing stalling in DriveTrain");
            telemetry.addData("Combined Current:", robot.drive.getCurrent());
            telemetry.addData("Voltage:", robot.drive.getVoltage());

        } else if (robot.drive.isBrownout()) {
            telemetry.addLine("Motor is experiencing brownout in DriveTrain");
            telemetry.addData("Combined Current:", robot.drive.getCurrent());
            telemetry.addData("Voltage:", robot.drive.getVoltage());
        }

        if (armButtonPressed) {
            robot.arm.stepArm(Constants.Direction.DOWN);
        } else if (armButtonReversed) {
            robot.arm.stepArm(Constants.Direction.UP);
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        robot.drive.stop();
        robot.shooter.stopShooter();
        robot.indexer.stop();
        robot.intake.stopIntake();
    }
}
