package org.firstinspires.ftc.teamcode.OpModes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.Utility.Constants.TARGET_TPS;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Utility.OpModeStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utility.DrivetrainCurrentMonitor;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "Start In Front of Hive", group = "Autonomous")
public class StartInFrontOfHive extends LinearOpMode {

    private Robot robot;
    private Follower follower;

    private DrivetrainCurrentMonitor driveCurrentMonitor;

    private List<LynxModule> lynxModules;

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime mechanismTimer = new ElapsedTime();

    private static final double AUTO_DURATION = 30.0;
    private static final double SPIN_TIME = 0.5;
    private static final double SHOOTING_TIME = 3.0;

    private Command activeCommand;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start =
            poseFactory.of(32.3173, 8.5265, -90);

    private final Pose path1 =
            poseFactory.of(56.3173, 15.6515, -90);

    private final Pose point2Start =
            poseFactory.of(56.3173, 15.6515, 270);

    private final Pose point2 =
            poseFactory.of(9.2579, 91.7981, 0);

    private final Pose point2Control1 =
            poseFactory.of(12.6485, 37.8959, 0);

    @Override
    public void runOpMode() {

        Scheduler.reset();

        robot = new Robot(hardwareMap);

        follower = Constants.create(hardwareMap);

        driveCurrentMonitor = new DrivetrainCurrentMonitor(hardwareMap);

        follower.setPose(start);
        follower.update();

        lynxModules = hardwareMap.getAll(LynxModule.class);

        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
        }

        telemetry.addLine("Autonomous initialized");
        telemetry.addLine("Pedro Pathing initialized");
        telemetry.addLine("Drivetrain current monitoring enabled");

        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        autoTimer.reset();

        activeCommand = autoRoutine();

        schedule(activeCommand);

        while (opModeIsActive()
                && autoTimer.seconds() < AUTO_DURATION
                && Scheduler.isScheduled(activeCommand)) {

            // Clear cached bulk data once per loop.
            for (LynxModule module : lynxModules) {
                module.clearBulkCache();
            }

            // Read drivetrain current without using motor encoder data.
            driveCurrentMonitor.update();

            follower.update();

            Scheduler.execute();

            telemetry.addData(
                    "Time:",
                    autoTimer.seconds()
            );

            telemetry.addData(
                    "Time Remaining:",
                    Math.max(
                            0,
                            AUTO_DURATION - autoTimer.seconds()
                    )
            );

            telemetry.addData("X:", follower.pose().x());
            telemetry.addData("Y:", follower.pose().y());

            telemetry.addData(
                    "Heading:",
                    follower.pose().heading()
            );

            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Current Path Distance Remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path Number",
                        follower.pathIndex()
                );
            }

            // Drivetrain current telemetry.
            addDriveCurrentTelemetry();

            telemetry.update();

            idle();
        }

        if (activeCommand != null
                && Scheduler.isScheduled(activeCommand)) {

            Scheduler.cancel(activeCommand);
        }

        // Save the final autonomous pose for TeleOp.
        OpModeStorage.autoEndPose = follower.pose();
        OpModeStorage.hasAutoEndPose = true;

        stopMechanisms();
    }

    public Command autoRoutine() {

        return sequential(
                follow(follower, path1()),
                shootingRoutine(),
                follow(follower, path2())
        );
    }

    public Command shootingRoutine() {

        return sequential(

                // Spin up the shooter.
                Command.build()
                        .setStart(mechanismTimer::reset)
                        .setExecute(
                                () -> robot.shooter.runShooter(TARGET_TPS)
                        )
                        .setDone(
                                () -> mechanismTimer.seconds() >= SPIN_TIME
                        )
                        .setEnd(endCondition -> {
                        }),

                // Feed game elements while the shooter runs.
                Command.build()
                        .setStart(mechanismTimer::reset)
                        .setExecute(() -> {

                            robot.shooter.runShooter(TARGET_TPS);

                            robot.indexer.startIndexer(1, 1, 1);
                        })
                        .setDone(
                                () -> mechanismTimer.seconds() >= SHOOTING_TIME
                        )
                        .setEnd(endCondition -> stopMechanisms())
        );
    }

    private void stopMechanisms() {

        robot.indexer.stop();
        robot.shooter.stopShooter();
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

    public Path path1() {

        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {

        return Paths.curve(
                point2Start,
                point2Control1,
                point2
        ).linear(point2Start, point2);
    }
}