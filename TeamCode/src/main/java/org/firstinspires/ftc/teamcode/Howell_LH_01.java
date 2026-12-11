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
import com.pedropathing.ivy.commands.Commands;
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

@Autonomous(name = "Howell_LH_01", group = "Autonomous", preselectTeleOp = "ExampleTeleOp")
public class Howell_LH_01 extends LinearOpMode {

    private Follower follower;

    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    private LauncherSubsystem launcher;

    private HiveVision hiveVision;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62, 132, -90);

    private final Pose point1 = poseFactory.of(48, 110, -90);
    private final Pose point2 = poseFactory.of(48, 129, -90);

    private final Pose point3 = poseFactory.of(48, 110, -90);   // Copy of point 1

    private final Pose point4 = poseFactory.of(62, 132, -90);    // Copy of start

    private final Pose park = poseFactory.of(20, 121, 173.4124);
    private final Pose parkControl = poseFactory.of(46.0525, 117.2984, 0);

    // Autonomous routine
    public Command autoRoutine() {

        intake = new IntakeSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        launcher = new LauncherSubsystem(hardwareMap);

//        launcher.runAtRpm(2075);
//        int wait_count = 1;
//        while (wait_count < 70) {
//            if (hiveVision.seesGroupBCluster()) {
//                break;
//            }
//
//            try {
//                Thread.sleep(100);
//            }
//            catch(Exception ex) {
//                break;
//            }
//            wait_count++;
//        }
//
//        if(wait_count >= 70) {
//            return sequential(
//                    follow(follower, skip_to_park())
//            );
//        }


        return parallel(
                launcher.runAtRpm(2075),
                sequential(
                        waitMs(2000),
                        parallel(
                                feeder.feedCommand(),
                                intake.runForward()
                        ),
                        waitMs(5000),
                        feeder.stopCommand(),
                        follow(follower, path1()),
                        intake.stingerOut(),
                        follow(follower, path2()),
                        waitMs(3000),
                        follow(follower, path3()),
                        intake.stingerRetract(),
                        intake.stopCommand(),
                        follow(follower, path4()),
                        feeder.feedCommand(),
                        waitMs(4000),
//                        parallel(
//                                intake.stopCommand(),
//                                feeder.stopCommand()
//                        ),
                        feeder.stopCommand(),
                        follow(follower, path_park())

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
        return Paths.line(point1, point2).linear(point1, point2);
    }
    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }
    public Path path4() {
        return Paths.line(point3, point4).linear(point3, point4);
    }
    public Path path_park() {
        return Paths.curve(point4, parkControl, park).tangent();
    }

    public Path skip_to_park() {
        return Paths.curve(start, parkControl, park).tangent();
    }
}
