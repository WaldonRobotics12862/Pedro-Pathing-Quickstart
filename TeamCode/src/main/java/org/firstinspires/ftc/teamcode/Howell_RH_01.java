package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVision;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;

@Autonomous(name = "Howell_RH_01", group = "Autonomous", preselectTeleOp = "ExampleTeleOp")
public class Howell_RH_01 extends LinearOpMode {

    private Follower follower;

    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    private LauncherSubsystem launcher;

    private HiveVision hiveVision;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59, 9, 90);
    private final Pose point1 = poseFactory.of(27, 47, 0);
    private final Pose point2 = poseFactory.of(15, 47, 0);
    private final Pose point3 = poseFactory.of(27, 47, 0); // Copy of point 1, can be changed for tuning the behavior
    private final Pose point4 = poseFactory.of(60, 9, 90); // copy of start, can be changed for tuning the behavior
    private final Pose cp_path4 = poseFactory.of(60, 23, 0);
    
    private final Pose park = poseFactory.of(13, 92, 90);
    private final Pose cp_park = poseFactory.of(15.1337, 40.7019, 0);

    // Autonomous routine
    public Command autoRoutine() {
        // Initialise subsystems
        intake = new IntakeSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        launcher = new LauncherSubsystem(hardwareMap);
        hiveVision = new HiveVision(hardwareMap, "Webcam 1");

        return parallel(
                launcher.runAtRpm(2075),
                sequential(
                        waitMs(2000),
                        parallel(
                                feeder.feedCommand(),
                                intake.runForward()
                        ),
                        waitMs(4000),
                        parallel(
                                intake.stopCommand(),
                                feeder.stopCommand()
                        ),

                        follow(follower, path1()),
                        intake.stingerOut(),
                        intake.runForward(),
                        waitMs(2000),

                        follow(follower, path2()),
                        waitMs(5000),

                        follow(follower, path3()),
                        intake.stingerRetract(),
                        intake.stopCommand(),
                        follow(follower, path4()),

                        feeder.feedCommand(),

                        waitMs(4000),

                        feeder.stopCommand(),

                        follow(follower, path_to_park())
                )
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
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
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).reverseTangent();
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.curve(point3, cp_path4, point4).reverseTangent().with(Constants.foresightConfig.maxPathSpeed.at(0.6));
    }

    public Path path_to_park() {
        return Paths.curve(point4, cp_park, park).tangent();
    }
}
