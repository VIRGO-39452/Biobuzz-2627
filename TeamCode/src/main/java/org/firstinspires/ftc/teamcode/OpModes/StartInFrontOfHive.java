package org.firstinspires.ftc.teamcode.OpModes;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.Constants.TARGET_TPS;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Logging.OpModeStorage;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Start In Front of Hive", group = "Autonomous")
public class StartInFrontOfHive extends LinearOpMode {
    private Robot robot;
    private Follower follower;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime mechanismTimer = new ElapsedTime();

    private static final double AUTO_DURATION = 30.0;
    private static final double SPIN_TIME = 0.5;
    private static final double SHOOTING_TIME = 3.0;
    private Command activeCommand;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(32.3173, 8.5265, -90);
    private final Pose path1 = poseFactory.of(56.3173, 15.6515, -90);
    private final Pose point2Start = poseFactory.of(56.3173, 15.6515, 270);
    private final Pose point2 = poseFactory.of(9.2579, 91.7981, 0);
    private final Pose point2Control1 = poseFactory.of(12.6485, 37.8959, 0);

    // Autonomous routine

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new Robot(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("Autonomous Initialized");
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

            follower.update();
            Scheduler.execute();

            telemetry.addData("Time: ", autoTimer.seconds());
            telemetry.addData(
                    "Time Remaining: ",
                    Math.max(0, AUTO_DURATION - autoTimer.seconds())
            );

            telemetry.addData("x:", follower.pose().x());
            telemetry.addData("y:", follower.pose().y());
            telemetry.addData("Heading:", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();

            idle();
        }

        if (activeCommand != null && Scheduler.isScheduled(activeCommand)) {

            Scheduler.cancel(activeCommand);
        }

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

                Command.build()
                        .setStart(mechanismTimer::reset)

                        .setExecute(() ->
                                robot.shooter.runShooter(
                                        TARGET_TPS
                                )
                        )

                        .setDone(() ->
                                mechanismTimer.seconds() >= SPIN_TIME
                        )

                        .setEnd(endCondition -> {

                        }),

                Command.build()
                        .setStart(mechanismTimer::reset)

                        .setExecute(() -> {

                            // Maintain shooter velocity
                            robot.shooter.runShooter(
                                    TARGET_TPS
                            );

                            // Feed game elements
                            robot.indexer.startIndexer(1, 1);
                        })

                        .setDone(() ->
                                mechanismTimer.seconds() >= SHOOTING_TIME
                        )

                        .setEnd(endCondition -> {
                            stopMechanisms();
                        })
        );
    }

    private void stopMechanisms() {
        robot.indexer.stop();
        robot.shooter.stopShooter();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }
}

