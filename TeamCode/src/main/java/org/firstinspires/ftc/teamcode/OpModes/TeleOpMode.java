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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utility.AutoShoot;
import org.firstinspires.ftc.teamcode.Utility.DrivetrainCurrentMonitor;
import org.firstinspires.ftc.teamcode.Utility.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@TeleOp(name = "Main TeleOp")
public class TeleOpMode extends OpMode {

    private static final double STICK_DEADZONE = 0.1;
    private static final float TRIGGER_DEADZONE = 0.05f;
    private static final double REVERSE_SHOOTER_TPS = 1250.0;
    private static final double INDEXER_POWER = 1.0;
    private static final double DRIVER_FIELD_OFFSET = -Math.PI / 2.0;
    private static final Pose DEFAULT_START_POSE = new Pose(32.3173, 8.5265, 0); // where the bot should start

    // gamepad1 control fields
    private double g1ForwardInput = 0.0;
    private double g1StrafeInput = 0.0;
    private double g1TurnInput = 0.0;
    private float g1DriveForwardTrigger = 0.0f;
    private float g1DriveBackwardTrigger = 0.0f;

    // gamepad2 control fields
    private boolean g2IntakeReverse = false;
    private float g2IntakeTrigger = 0.0f;
    private float g2ShooterTrigger = 0.0f;
    private boolean g2ReverseIndexer = false;
    private boolean g2ReverseShooter = false;
    private boolean g2AutoShoot = false;
    private boolean g2ArmDownPressed = false;
    private boolean g2ArmUpPressed = false;

    // edge-detection latches so holding dpad doesnt reset the arm timer
    private boolean prevArmDownPressed = false;
    private boolean prevArmUpPressed = false;

    private Follower follower;
    private Robot robot;
    private DrivetrainCurrentMonitor driveCurrentMonitor;
    private List<LynxModule> lynxModules;

    private final ElapsedTime shooterReadyTimer = new ElapsedTime();
    private boolean shooterWasReady = false;
    private boolean shooterStable = false;

    private boolean lastDriveAnalog = false;
    private double lastDrive = 0.0;
    private double lastStrafe = 0.0;
    private double lastTurn = 0.0;

    @Override
    public void init() {
        robot = new Robot(hardwareMap); // get robot
        follower = Constants.create(hardwareMap); // init pedro
        driveCurrentMonitor = new DrivetrainCurrentMonitor(hardwareMap); // brownout detection

        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL); // reset cache every loop, clearer voltage info
        }

        // set up slothboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("Main TeleOp Initialized\nPedro w/ Field-centric drive\nDrive current monitor");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.hasAutoEndPose ? OpModeStorage.autoEndPose : DEFAULT_START_POSE); // start at autos ending pose
        follower.update();
    }

    @Override
    public void loop() {
        // get brownout info
        for (LynxModule module : lynxModules) {
            module.clearBulkCache();
        }
        driveCurrentMonitor.update();

        // read controls
        pollControls();

        // subsystem code
        updateIntake();
        updateArm();

        if (g2AutoShoot) {
            autoAimShoot();
        } else {
            follower.manual(computeDrivePowers());
            updateShooterAndIndexer(TARGET_TPS, false);
        }

        // update pedro once per loop
        follower.update();

        // safeguards
        updateSafeguards();

        // telemetry
        addBaseTelemetry();
        telemetry.update();
    }

    private void pollControls() {
        // GAMEPAD 1: driver
        // left joystick y, move bot up and down
        g1ForwardInput = -gamepad1.left_stick_y;

        // left joystick x, strafing
        g1StrafeInput = gamepad1.left_stick_x;

        // right joystick x, turn the bot
        g1TurnInput = gamepad1.right_stick_x * 0.75f;

        // FOR SHUBHAM: right trigger to move bot forward
        g1DriveForwardTrigger = gamepad1.right_trigger;

        // FOR SHUBHAM: left trigger to move bot backward
        g1DriveBackwardTrigger = gamepad1.left_trigger;

        // GAMEPAD 2: operator
        // left trigger, run intake
        g2IntakeTrigger = gamepad2.left_trigger;

        // left bumper, reverse intake
        g2IntakeReverse = gamepad2.left_bumper;

        // right trigger, run shooter + indexer (coupled & timed)
        g2ShooterTrigger = gamepad2.right_trigger;

        // right set of buttons on the left (X / Square), reverse indexer
        g2ReverseIndexer = gamepad2.x;

        // right set of buttons on the bottom (A / Triangle), reverse shooter
        g2ReverseShooter = gamepad2.a;

        // right set of buttons on the right (B / Circle), auto aim and shooter
        g2AutoShoot = gamepad2.b;

        // dpad down, put arm down
        g2ArmDownPressed = gamepad2.dpad_down;

        // dpad up, put arm up
        g2ArmUpPressed = gamepad2.dpad_up;
    }

    private DrivePowers computeDrivePowers() {
        lastDriveAnalog = Math.abs(g1ForwardInput) > STICK_DEADZONE
                || Math.abs(g1TurnInput) > STICK_DEADZONE
                || Math.abs(g1StrafeInput) > STICK_DEADZONE; // if we use the joysticks, otherwise we use the triggers

        double drive;
        double strafe = 0.0;
        double turn = 0.0;

        if (lastDriveAnalog) {
            // read from joysticks
            drive = Math.abs(g1ForwardInput) <= STICK_DEADZONE ? 0.0 : g1ForwardInput;
            turn = Math.abs(g1TurnInput) <= STICK_DEADZONE ? 0.0 : g1TurnInput;
            strafe = Math.abs(g1StrafeInput) <= STICK_DEADZONE ? 0.0 : g1StrafeInput;
        } else {
            // read from triggers
            double triggerDrive = g1DriveForwardTrigger - g1DriveBackwardTrigger;
            drive = Math.abs(triggerDrive) <= TRIGGER_DEADZONE ? 0.0 : triggerDrive;
        }

        lastDrive = drive;
        lastStrafe = strafe;
        lastTurn = turn;

        // brownout detection, cut by a quarter if detected
        double scale = driveCurrentMonitor.getPowerScale();
        drive *= scale;
        strafe *= scale;
        turn *= scale;

        // these were inversed so multiply by -1
        strafe *= -1;
        turn *= -1;

        telemetry.addData("Raw joystick x", -gamepad1.left_stick_x);
        telemetry.addData("Raw joystick y", -gamepad2.left_stick_y);
        telemetry.addData("Command forward", drive);
        telemetry.addData("Command strafe", strafe);
        telemetry.addData("Turn", turn);

        // use pedro
        return new DrivePowers(
                drive, strafe, turn // field offset cause drive team to the right of the bot
        );
    }

    private void autoAimShoot() {
        Pose currPose = follower.pose(); // get current pose
        Pose chosenPose = null;

        // lock in dead zones
        // if y of bot is less than y of lower shooter, target lower hive
        // if y of bot is greater than y of higher shooter, target higher hive
        // returns null if y is between the y vals of the hives bc impossible to shoot
        if (currPose.y() < AutoShoot.lowerHive.y()) {
            chosenPose = AutoShoot.lowerHive;
        } else if (currPose.y() > AutoShoot.upperHive.y()) {
            chosenPose = AutoShoot.upperHive;
        }

        if (chosenPose == null) {
            telemetry.addLine("Invalid position to AutoShoot."); // tell operator u cant shoot from here
            follower.manual(computeDrivePowers()); // use default drive mode
            updateShooterAndIndexer(TARGET_TPS, false); // do regular TPS for shooter + indexer
            return; // exit function
        }

        double deltaX = chosenPose.x() - currPose.x(); // horiz distance
        double deltaY = chosenPose.y() - currPose.y(); // vert distance
        double distance = Math.hypot(deltaX, deltaY); // shortest distance (using trig)

        double targetTps = AutoShoot.model(distance); // AI MODEL YAYYYYYYYYY (dedicated to jasmin (dont remove))

        double bearingToTarget = Math.atan2(deltaY, deltaX); // use trig again for angle to turn
        double desiredChassisHeading = AngleUnit.normalizeRadians(bearingToTarget + Math.PI); // add pi (180 deg) because shooter is in the back

        // make the bot go to the pose
        follower.hold(new Pose(
                currPose.x(),
                currPose.y(),
                desiredChassisHeading
        ));

        // run shooter at the MACHINE LEARNING MODELS PREDICTED TPS!
        updateShooterAndIndexer(targetTps, true);
    }

    private void updateIntake() {
        if (g2IntakeReverse) {
            robot.intake.runIntake(1.0); // reverse intake
        } else if (g2IntakeTrigger > TRIGGER_DEADZONE) {
            robot.intake.runIntake(-g2IntakeTrigger); // regular intake
        } else {
            robot.intake.stopIntake(); // stop intake as default
        }
    }

    private void updateArm() {
        if (g2ArmDownPressed && !prevArmDownPressed) {
            robot.arm.startArmDown();
        } else if (g2ArmUpPressed && !prevArmUpPressed) {
            robot.arm.startArmUp();
        }

        prevArmDownPressed = g2ArmDownPressed;
        prevArmUpPressed = g2ArmUpPressed;

        robot.arm.update();
    }

    private void updateShooterAndIndexer(double target_TeePS, boolean autoShootActive) {
        double currentTPS = robot.shooter.logging().getSpeed();
        double effectiveTrigger = autoShootActive ? 1.0 : g2ShooterTrigger;
        double targetTPS = effectiveTrigger * target_TeePS;

        if (effectiveTrigger > TRIGGER_DEADZONE) {
            // run shooter
            robot.shooter.runShooter(-targetTPS);

            double tpsError = Math.abs(Math.abs(targetTPS) - Math.abs(currentTPS));
            boolean withinTolerance = tpsError <= 50.0;

            // make sure shooter is stable for 1 second before starting indexer
            if (withinTolerance) {
                if (!shooterWasReady) {
                    shooterReadyTimer.reset();
                    shooterWasReady = true;
                }
                shooterStable = shooterReadyTimer.seconds() >= 1.0;
            } else {
                resetShooterStability();
            }

            // wait until shooter is stable to start feeding balls
            if (shooterStable) startIndexerFull(false);
            else robot.indexer.stop();

            // telemetry
            telemetry.addData(
                    "Shooter",
                    "tol=" + withinTolerance + " tps=" + currentTPS + " targetTPS=" + targetTPS
                            + " err=" + tpsError + " stbl=" + shooterStable
                            + " V=" + robot.shooter.getVoltage() + " A=" + robot.shooter.getCurrent()
            );

            return; // continue next loop
        }

        // reset indexer + shooter
        resetShooterStability();

        // reverse indexer
        if (g2ReverseIndexer) startIndexerFull(true);
        else robot.indexer.stop();

        // reverse shooter
        if (g2ReverseShooter) robot.shooter.runShooter(REVERSE_SHOOTER_TPS);
        else robot.shooter.stopShooter();
    }

    private void startIndexerFull(boolean reverse) {
        int mul = reverse ? 1 : -1;
        robot.indexer.startIndexer(mul * INDEXER_POWER, mul * INDEXER_POWER, mul * INDEXER_POWER);
    }

    private void resetShooterStability() {
        shooterWasReady = false;
        shooterStable = false;
    }

    private void updateSafeguards() {
        if (robot.shooter.isBrownout()) { // telemetry if brownout
            telemetry.addData(
                    "Shooter Safeguard",
                    "!BROWNOUT V=" + robot.shooter.getVoltage() + " A=" + robot.shooter.getCurrent()
            );
        } else if (robot.shooter.isStalled()) { // telemetry if stalling
            String msg = "!STALL V=" + robot.shooter.getVoltage()
                    + " A=" + robot.shooter.getCurrent()
                    + " retries=" + robot.shooter.numRetries;
            if (robot.shooter.numRetries == 2) msg = msg + " MAX_RETRIES_STOP";
            telemetry.addData("Shooter Safeguard", msg);
        }
    }

    private void addBaseTelemetry() { // base telemetry
        Pose p = follower.pose();
        telemetry.addData("Pose", "x=" + p.x() + " y=" + p.y() + " hDeg=" + Math.toDegrees(p.heading()));
        telemetry.addData(
                "Drive",
                (lastDriveAnalog ? "Analog" : "Triggers")
                        + " f=" + lastDrive + " s=" + lastStrafe + " t=" + lastTurn
        );
        telemetry.addData(
                "Drive Amps",
                "FL=" + driveCurrentMonitor.getFrontLeftCurrent()
                        + " FR=" + driveCurrentMonitor.getFrontRightCurrent()
                        + " BL=" + driveCurrentMonitor.getBackLeftCurrent()
                        + " BR=" + driveCurrentMonitor.getBackRightCurrent()
                        + " tot=" + driveCurrentMonitor.getTotalCurrent()
        );
        telemetry.addData("Arm", "busy=" + robot.arm.isBusy());
    }

    @Override
    public void stop() {
        // stop subsystems
        robot.shooter.stopShooter();
        robot.indexer.stop();
        robot.intake.stopIntake();
        robot.arm.stop();
        follower.stop(); // stop pedro

        driveCurrentMonitor.reset(); // reset brownout detection
    }
}