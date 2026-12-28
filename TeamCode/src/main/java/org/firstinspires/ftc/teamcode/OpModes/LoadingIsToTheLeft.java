
package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Logging.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "Loading is to the left", group = "Autonomous")
public class LoadingIsToTheLeft extends LinearOpMode {

    private Follower follower;
    private List<LynxModule> allHubs;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9.285, 61.2094, 0);
    private final Pose path1 = poseFactory.of(31.6019, 61.2797, 0);
    private final Pose point2Start = poseFactory.of(31.6019, 61.2797, 0);
    private final Pose point2 = poseFactory.of(10.4165, 89.9787, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
        );
    }

    @Override
    public void runOpMode() {

        // Initialize bulk caching on both hubs.
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
        }

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        follower.setPose(start);

        // Clear cache before initial follower update.
        clearBulkCaches();
        follower.update();

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {

            // Clear cached readings once per loop.
            clearBulkCaches();

            // Update localization and path following.
            follower.update();

            // Execute scheduled commands.
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Current path distance remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path number",
                        follower.pathIndex()
                );
            }

            telemetry.update();
        }

        // Save final autonomous pose.
        OpModeStorage.autoEndPose = follower.pose();
        OpModeStorage.hasAutoEndPose = true;

        // Stop drivetrain.
        follower.stop();
    }

    private void clearBulkCaches() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }
}
