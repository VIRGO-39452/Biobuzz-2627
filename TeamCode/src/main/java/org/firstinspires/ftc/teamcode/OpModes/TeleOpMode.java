package org.firstinspires.ftc.teamcode.OpModes;

import static org.firstinspires.ftc.teamcode.Constants.TARGET_TPS;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Logging.OpModeStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

// TODO fix safeguards
@TeleOp(name = "Main TeleOp")
public class TeleOpMode extends OpMode {

    private Follower follower;
    private Robot robot;
    private boolean indexerFeeding = false;
    private final ElapsedTime shooterReadyTimer = new ElapsedTime();
    private boolean shooterWasReady = false;
    private boolean shooterStable = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);

        follower = org.firstinspires.ftc.teamcode.pedro.Constants
                .create(hardwareMap);

        telemetry.addLine("TeleOp initialized");
        telemetry.addLine("PedroPathing initialized");
        telemetry.addLine("Field-centric mode enabled");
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


        // button presses
        double driveForward = -gamepad1.left_stick_y; // up and down for forwards and backwards
        double strafeBtn = gamepad1.left_stick_x;
        double driveTurn = gamepad1.right_stick_x * 0.75; // left and right for turning, x0.75 is to reduce sensitivity
        boolean intakeIsReversed = gamepad2.left_bumper;
        float intakeTrigger = gamepad2.left_trigger;
        float shooterIndexerKey = gamepad2.right_trigger;
        double shooterTargetRPM = (double) shooterIndexerKey * Utils.calculateActualRPM(TARGET_TPS);
        boolean shooterIndexerTurbo = gamepad2.right_bumper;
        double indexerPower = 1;

        boolean driveSetSpeed = gamepad1.dpad_up;
        boolean driveReverseSetSpeed = gamepad1.dpad_down;
        boolean reverseShooter = gamepad2.b; // circle, reverse shooter
        boolean reverseIndexer = gamepad2.x; // square, reverse indexer
        double turboTargetRPM = Utils.calculateActualRPM(TARGET_TPS);

        float driveBackwardTrigger = gamepad1.left_trigger;
        float driveForwardTrigger = gamepad1.right_trigger;
        boolean turnLeftBumper = gamepad1.left_bumper;
        boolean turnRightBumper = gamepad1.right_bumper;

        boolean armUp = gamepad2.y; // triangle, up arm
        boolean armDown = gamepad2.a; // cross, down arm

        // DriveTrain
        double drive = 0;
        double strafe = 0;
        double turn = 0;

        boolean analogMode = Math.abs(driveForward) > 0.1
                || Math.abs(driveTurn) > 0.1
                || Math.abs(strafeBtn) > 0.1;

        if (analogMode) {
            // with L3/R3
            drive = Math.abs(driveForward) <= 0.1 ? 0 : driveForward;
            turn = Math.abs(driveTurn) <= 0.1 ? 0 : driveTurn;
            strafe = Math.abs(strafeBtn) <= 0.1 ? 0 : strafeBtn;
        } else {
            // R2/L2 with deadzone
            double triggerDrive = driveForwardTrigger - driveBackwardTrigger;
            drive = Math.abs(triggerDrive) <= 0.05 ? 0 : triggerDrive;

            // d-pad overrides trigger movement
            if (driveSetSpeed) {
                drive = 0.75;
            } else if (driveReverseSetSpeed) {
                drive = -0.75;
            }

            // R1/L1
            if (turnLeftBumper) {
                turn -= 0.25;
            }
            if (turnRightBumper) {
                turn += 0.25;
            }
        }

        double driverFieldOffset = -Math.PI / 2; // cause drivers are to the side instead of at the back of the bot

        // Convert robot-centric joystick inputs into field-centric powers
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

        telemetry.addData("Driving Mode:", analogMode ? "Analog" : "Buttons");
        telemetry.addData("Forward:", drive);
        telemetry.addData("Strafe:", strafe);
        telemetry.addData("Turn:", turn);

        // Intake
        float deadzone = 0.05f;

        if (intakeIsReversed) { // if reversed...
            robot.intake.runIntake(1);   // reverse
        } else if (intakeTrigger > deadzone) { // if the trigger amt is more than deadzone
            robot.intake.runIntake(-intakeTrigger);  // normal
        } else { // finally if the trigger is not greater than the deadzone we want to inactivate b/c we'd still be feeding some small amount
            robot.intake.stopIntake();
        }

        // Shooter + Indexer
        if (shooterIndexerTurbo) {
            robot.shooter.runShooter(Utils.calculateActualRPM(1250.0));
            robot.indexer.startIndexer(indexerPower, indexerPower);

            double realPower = robot.shooter.logging().getPower();
            double actualRPM = Math.abs(Utils.calculateActualRPM(robot.shooter.logging().getSpeed()));
            double currentLeftIndexerPower = robot.indexer.logging().getLeftPower();
            double currentRightIndexerPower = robot.indexer.logging().getRightPower();

            telemetry.addData("Indexer Left Power:", currentLeftIndexerPower);
            telemetry.addData("Indexer Right Power:", currentRightIndexerPower);
            telemetry.addData("Indexer Reversed (unexpected)?:", currentLeftIndexerPower > 0);
            telemetry.addData("Shooter Power:", realPower);
            telemetry.addData("Reversed (unexpected)?:", realPower > 0);
            telemetry.addData("Target TPS:", 1250.0);
            telemetry.addData("Actual TPS:", robot.shooter.logging().getSpeed());
            telemetry.addData("RPM Error:", turboTargetRPM - actualRPM);
            telemetry.addData("Ready to Feed:", indexerFeeding);
        } else if (shooterIndexerKey > deadzone) {

            robot.shooter.runShooter(shooterTargetRPM);

            double actualRPM = Math.abs(
                    Utils.calculateActualRPM(robot.shooter.logging().getSpeed())
            );

            boolean withinTolerance =
                    Math.abs(TARGET_TPS) - Math.abs(robot.shooter.logging().getPower()) <= 8.0;

            telemetry.addData("withiin tolerance:", withinTolerance);
            telemetry.addData("current tps:", robot.shooter.logging().getPower());
            telemetry.addData("error:", Math.abs(TARGET_TPS) - Math.abs(robot.shooter.logging().getPower()));

            if (withinTolerance) {

                if (!shooterWasReady) {
                    shooterReadyTimer.reset();
                    shooterWasReady = true;
                }

                shooterStable = shooterReadyTimer.seconds() >= 1.5;

            } else {
                shooterWasReady = false;
                shooterStable = false;
            }

            indexerFeeding = Utils.isReadyToFeed(
                    shooterTargetRPM,
                    actualRPM,
                    indexerFeeding
            ) && shooterStable;

            // Right trigger reverses indexer while still controlling shooter RPM
            if (gamepad2.right_trigger > deadzone) {
                if (withinTolerance) {
                    robot.indexer.startIndexer(indexerPower, indexerPower);
                }
            } else if (indexerFeeding) {
                if (withinTolerance) {
                    robot.indexer.startIndexer(indexerPower, indexerPower);
                }
            } else {
                robot.indexer.stop();
            }

            telemetry.addData("Target RPM:", shooterTargetRPM);
            telemetry.addData("Actual RPM:", actualRPM);
            telemetry.addData("RPM Error:", shooterTargetRPM - actualRPM);
            telemetry.addData("Stable:", shooterStable);
            telemetry.addData("Ready to Feed:", indexerFeeding);
            telemetry.addData("Shooter Voltage:", robot.shooter.getVoltage());
            telemetry.addData("Shooter Current:", robot.shooter.getCurrent());
        } else if (reverseIndexer || reverseShooter) {
            indexerFeeding = false;

            if (reverseIndexer) {
                robot.indexer.startIndexer(indexerPower, indexerPower);
            } else robot.indexer.stop();

            if (reverseShooter) {
                robot.shooter.runShooter(-1 * Utils.calculateActualRPM(1250));
            } else robot.shooter.stopShooter();
        } else {
            indexerFeeding = false;
            robot.shooter.stopShooter();
            robot.indexer.stop();
        }

        // shooter safeguards
        if (robot.shooter.isBrownout()) {
            telemetry.addLine("Motor is experiencing brownout in Shooter");
            telemetry.addData("Current:", robot.shooter.getCurrent());
            telemetry.addData("Voltage:", robot.shooter.getVoltage());
        } else if (robot.shooter.isStalled()) {
            telemetry.addLine("Motor is stalling in Shooter");
            telemetry.addData("Current:", robot.shooter.getCurrent());
            telemetry.addData("Voltage:", robot.shooter.getVoltage());
            telemetry.addData("Retries: ", robot.shooter.numRetries);

            if (robot.shooter.numRetries == 2) {
                telemetry.addLine("Shooter has hit max retries, STOP the Shooter");
            }
        }

        // drivetrain safeguards
        if (robot.drive.isStalled()) {
            telemetry.addLine("Motor is stalling in DriveTrain");
            telemetry.addData("Combined Current:", robot.drive.getCurrent());
            telemetry.addData("Voltage:", robot.drive.getVoltage());
        } else if (robot.drive.isBrownout()) {
            telemetry.addLine("Motor is experiencing brownout in DriveTrain");
            telemetry.addData("Combined Current:", robot.drive.getCurrent());
            telemetry.addData("Voltage:", robot.drive.getVoltage());
        }

        // Arm
        if (armUp){
            robot.arm.armUp();
        }

        else if (armDown){
            robot.arm.armDown();
        }

        telemetry.update(); // :D

    }

    @Override
    public void stop() {
        follower.stop();
        robot.shooter.stopShooter();
        robot.indexer.stop();
        robot.intake.stopIntake();
    }
}
