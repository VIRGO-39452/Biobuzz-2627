package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.Utility.Constants.TARGET_TPS;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Utility.AutoShoot;
import org.firstinspires.ftc.teamcode.Utility.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Two Tip Auto", group = "Autonomous")
public class TwoTipAuto extends LinearOpMode {
    private Robot robot;
    private Follower follower;

    private final ElapsedTime mechanismTimer = new ElapsedTime();
    private static final double MAX_SPIN_TIME = 3.5; // safety fallback so auto doesn't hang
    private double lastTargetTps = TARGET_TPS;
    private static final double SHOOTING_TIME = 8.0;
    private static final double TPS_TOLERANCE = 50.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(55.6857, 9.6537, -90);
    private final Pose path1 = poseFactory.of(56.035, 13.914, -90);
    private final Pose point2Start = poseFactory.of(56.035, 13.914, 180);
    private final Pose point2 = poseFactory.of(9.6998, 8.4585, 180);
    private final Pose point2Control1 = poseFactory.of(55.8287, 7.8885, 0);
    private final Pose point3Start = poseFactory.of(9.6998, 8.4585, 180);
    private final Pose point3 = poseFactory.of(56.1893, 127.6705, 90);
    private final Pose point3Control1 = poseFactory.of(24.5772, 113.9461, 0);
    private final Pose point4Start = poseFactory.of(56.1893, 127.6705, 90);
    private final Pose point4 = poseFactory.of(47.1004, 130.5709, 90);
    private final Pose point4Control1 = poseFactory.of(44.4535, 114.8864, 0);
    private final Pose point5Start = poseFactory.of(47.1004, 130.5709, 90);
    private final Pose point5 = poseFactory.of(56.056, 127.992, 90);
    private final Pose point6Start = poseFactory.of(56.056, 127.992, 90);
    private final Pose point6 = poseFactory.of(10.537, 89.8625, 0);
    private final Pose point6Control1 = poseFactory.of(41.7119, 84.0458, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                shootingRoutine(),
                deadline(
                        follow(follower, path2()),
                        runIntakeCommand()
                ),
                follow(follower, path3()),
                shootingRoutine(),
                deadline(
                        follow(follower, path4()),
                        runIntakeCommand(),
                        Command.build()
                                .setStart(() -> robot.arm.startArmDown())
                                .setExecute(() -> {})
                                .setDone(() -> false)
                                .setEnd(endCondition -> {})
                ),
                deadline(
                        follow(follower, path5()),
                        Command.build()
                                .setStart(() -> robot.arm.startArmUp())
                                .setExecute(() -> {})
                                .setDone(() -> false)
                                .setEnd(endCondition -> {})
                ),
                shootingRoutine(),
                follow(follower, path6())
        );
    }

    public Command runIntakeCommand() {
        return Command.build()
                .setStart(() -> robot.intake.runIntake(-1))
                .setExecute(() -> {})
                .setDone(() -> false)
                .setEnd((endCondition) -> robot.intake.stopIntake());
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new Robot(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        OpModeStorage.autoEndPose = follower.pose();
        OpModeStorage.hasAutoEndPose = true;
        stopMechanisms();
    }

    public Command shootingRoutine() {
        return sequential(

                // auto aim and spin up until TPS is within ±50 of target (or timeout).
                Command.build()
                        .setStart(mechanismTimer::reset)
                        .setExecute(() -> autoAimShootForAuto(false))
                        .setDone(() -> isShooterAtTargetTps(lastTargetTps)
                                || mechanismTimer.seconds() >= MAX_SPIN_TIME)
                        .setEnd(endCondition -> {
                        }),

                // feed game elements while continuing to auto-aim and shoot.
                Command.build()
                        .setStart(mechanismTimer::reset)
                        .setExecute(() -> autoAimShootForAuto(true))
                        .setDone(() -> mechanismTimer.seconds() >= SHOOTING_TIME)
                        .setEnd(endCondition -> stopMechanisms())
        );
    }

    private boolean isShooterAtTargetTps(double targetTps) {
        double currentTps = getCurrentShooterTps();
        return Math.abs(currentTps - targetTps) <= TPS_TOLERANCE;
    }

    private double getCurrentShooterTps() {
        return robot.shooter.logging().getSpeed();
    }

    private void autoAimShootForAuto(boolean feedIndexer) { // very creative name
        Pose currPose = follower.pose();
        Pose chosenPose = null;

        if (currPose.y() < AutoShoot.lowerHive.y()) {
            chosenPose = AutoShoot.lowerHive;
        } else if (currPose.y() > AutoShoot.upperHive.y()) {
            chosenPose = AutoShoot.upperHive;
        }

        if (chosenPose == null) {
            telemetry.addLine("Invalid position to AutoShoot");
            lastTargetTps = TARGET_TPS;
            updateShooterAndIndexer(TARGET_TPS, false);
            return;
        }

        double deltaX = chosenPose.x() - currPose.x();
        double deltaY = chosenPose.y() - currPose.y();
        double distance = Math.hypot(deltaX, deltaY);

        double targetTps = AutoShoot.model(distance);
        lastTargetTps = targetTps;

        double bearingToTarget = Math.atan2(deltaY, deltaX);
        double desiredChassisHeading =
                AngleUnit.normalizeRadians(bearingToTarget + Math.PI);

        follower.hold(new Pose(
                currPose.x(),
                currPose.y(),
                desiredChassisHeading
        ));

        updateShooterAndIndexer(targetTps, feedIndexer);
    }

    private void updateShooterAndIndexer(double targetTps, boolean feedIndexer) {
        telemetry.addData("!!!STUFF", robot.shooter.logging().getSpeed());
        robot.shooter.runShooter(-targetTps);
        if (feedIndexer) {
            robot.indexer.startIndexer(-1, -1, -1);
        } else {
            robot.indexer.stop();
        }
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

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }
}

