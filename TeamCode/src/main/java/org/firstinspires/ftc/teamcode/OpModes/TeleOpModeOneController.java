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

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utility.DrivetrainCurrentMonitor;
import org.firstinspires.ftc.teamcode.Utility.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@TeleOp(name = "Main TeleOp - One Controller")
public class TeleOpModeOneController extends OpMode {

    private static final double STICK_DEADZONE = 0.1;
    private static final float TRIGGER_DEADZONE = 0.05f;
    private static final double REVERSE_SHOOTER_TPS = 1250.0;
    private static final double SHOOTER_TOLERANCE_TPS = 10.0;
    private static final double SHOOTER_STABILITY_SECONDS = 1.0;
    private static final double INDEXER_POWER = 1.0;
    private static final double DRIVER_FIELD_OFFSET = -Math.PI / 2.0;
    private static final Pose DEFAULT_START_POSE = new Pose(32.3173, 8.5265, 0);

    // gamepad1 control fields
    private double g1ForwardInput = 0.0;
    private double g1StrafeInput = 0.0;
    private double g1TurnInput = 0.0;
    private float g1IntakeTrigger = 0.0f;
    private boolean g1IntakeReverse = false;
    private float g1ShooterTrigger = 0.0f;
    private boolean g1ReverseShooter = false;
    private boolean g1ReverseIndexer = false;

    private Follower follower;
    private Robot robot;
    private DrivetrainCurrentMonitor driveCurrentMonitor;
    private List<LynxModule> lynxModules;

    private final ElapsedTime shooterReadyTimer = new ElapsedTime();
    private boolean shooterWasReady = false;
    private boolean shooterStable = false;
    private boolean indexerFeeding = false;

    private boolean lastDriveAnalog = false;
    private double lastDrive = 0.0;
    private double lastStrafe = 0.0;
    private double lastTurn = 0.0;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        follower = Constants.create(hardwareMap);
        driveCurrentMonitor = new DrivetrainCurrentMonitor(hardwareMap);

        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("Main TeleOp One Controller\nPedro w/ Field-centric drive\nDrive current monitor");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.hasAutoEndPose ? OpModeStorage.autoEndPose : DEFAULT_START_POSE);
        follower.update();
    }

    @Override
    public void loop() {
        for (LynxModule module : lynxModules) {
            module.clearBulkCache();
        }
        driveCurrentMonitor.update();

        pollControls();

        follower.manual(computeDrivePowers());
        follower.update();

        updateIntake();
        updateShooterAndIndexer();

        updateSafeguards();
        addBaseTelemetry();
        telemetry.update();
    }

    private void pollControls() {
        g1ForwardInput = -gamepad1.left_stick_y;
        g1StrafeInput = gamepad1.left_stick_x;
        g1TurnInput = gamepad1.right_stick_x * 0.75;

        g1IntakeTrigger = gamepad1.left_trigger;
        g1IntakeReverse = gamepad1.left_bumper;

        g1ShooterTrigger = gamepad1.right_trigger;

        g1ReverseShooter = gamepad1.x;
        g1ReverseIndexer = gamepad1.a;
    }

    private DrivePowers computeDrivePowers() {
        lastDriveAnalog = Math.abs(g1ForwardInput) > STICK_DEADZONE
                || Math.abs(g1TurnInput) > STICK_DEADZONE
                || Math.abs(g1StrafeInput) > STICK_DEADZONE;

        double drive = 0.0;
        double strafe = 0.0;
        double turn = 0.0;

        if (lastDriveAnalog) {
            drive = Math.abs(g1ForwardInput) <= STICK_DEADZONE ? 0.0 : g1ForwardInput;
            strafe = Math.abs(g1StrafeInput) <= STICK_DEADZONE ? 0.0 : g1StrafeInput;
            turn = Math.abs(g1TurnInput) <= STICK_DEADZONE ? 0.0 : g1TurnInput;
        }

        drive = Math.max(-1.0, Math.min(1.0, drive));
        strafe = Math.max(-1.0, Math.min(1.0, strafe));
        turn = Math.max(-1.0, Math.min(1.0, turn));

        lastDrive = drive;
        lastStrafe = strafe;
        lastTurn = turn;

        double scale = driveCurrentMonitor.getPowerScale();
        drive *= scale;
        strafe *= scale;
        turn *= scale;

        return ManualDrive.fieldCentric(
                drive, strafe, turn, follower.pose().heading() + DRIVER_FIELD_OFFSET
        );
    }

    private void updateIntake() {
        if (g1IntakeReverse) {
            robot.intake.runIntake(-1.0);
        } else if (g1IntakeTrigger > TRIGGER_DEADZONE) {
            robot.intake.runIntake(g1IntakeTrigger);
        } else {
            robot.intake.stopIntake();
        }
    }

    private void updateShooterAndIndexer() {
        double currentTPS = robot.shooter.logging().getSpeed();

        if (g1ShooterTrigger > TRIGGER_DEADZONE) {
            double targetTPS = g1ShooterTrigger * TARGET_TPS;
            robot.shooter.runShooter(targetTPS);

            double tpsError = Math.abs(Math.abs(targetTPS) - Math.abs(currentTPS));
            boolean withinTolerance = tpsError <= SHOOTER_TOLERANCE_TPS;

            if (withinTolerance) {
                if (!shooterWasReady) {
                    shooterReadyTimer.reset();
                    shooterWasReady = true;
                }
                shooterStable = shooterReadyTimer.seconds() >= SHOOTER_STABILITY_SECONDS;
            } else {
                resetShooterStability();
            }

            indexerFeeding = shooterStable;
            if (indexerFeeding) startIndexerFull(false);
            else robot.indexer.stop();

            telemetry.addData(
                    "Shooter",
                    "mode=TRIGGER tol=" + withinTolerance + " tps=" + currentTPS + " targetTPS=" + targetTPS
                            + " err=" + tpsError + " stbl=" + shooterStable + " feed=" + indexerFeeding
                            + " pwr=" + robot.shooter.logging().getPower()
                            + " V=" + robot.shooter.getVoltage() + " A=" + robot.shooter.getCurrent()
            );
            return;
        }

        indexerFeeding = false;
        resetShooterStability();

        if (g1ReverseIndexer) startIndexerFull(true);
        else robot.indexer.stop();

        if (g1ReverseShooter) robot.shooter.runShooter(-REVERSE_SHOOTER_TPS);
        else robot.shooter.stopShooter();
    }

    private void startIndexerFull(boolean reverse) {
        int mul = reverse ? -1 : 1;
        robot.indexer.startIndexer(mul * INDEXER_POWER, mul * INDEXER_POWER, mul * INDEXER_POWER);
    }

    private void resetShooterStability() {
        shooterWasReady = false;
        shooterStable = false;
    }

    private void updateSafeguards() {
        if (robot.shooter.isBrownout()) {
            telemetry.addData(
                    "Shooter Safeguard",
                    "!BROWNOUT V=" + robot.shooter.getVoltage() + " A=" + robot.shooter.getCurrent()
            );
        } else if (robot.shooter.isStalled()) {
            String msg = "!STALL V=" + robot.shooter.getVoltage()
                    + " A=" + robot.shooter.getCurrent()
                    + " retries=" + robot.shooter.numRetries;
            if (robot.shooter.numRetries == 2) msg = msg + " MAX_RETRIES_STOP";
            telemetry.addData("Shooter Safeguard", msg);
        }
    }

    private void addBaseTelemetry() {
        Pose p = follower.pose();
        telemetry.addData("Pose", "x=" + p.x() + " y=" + p.y() + " hDeg=" + Math.toDegrees(p.heading()));
        telemetry.addData(
                "Drive",
                (lastDriveAnalog ? "Analog" : "Idle")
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
    }

    @Override
    public void stop() {
        robot.shooter.stopShooter();
        robot.indexer.stop();
        robot.intake.stopIntake();
        follower.stop();

        driveCurrentMonitor.reset();
    }
}