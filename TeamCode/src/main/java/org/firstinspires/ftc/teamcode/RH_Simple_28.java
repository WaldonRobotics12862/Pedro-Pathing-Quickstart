package org.firstinspires.ftc.teamcode;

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
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVision;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NeoDriver;

@Autonomous(name = "RH_Simple_28", group = "Autonomous", preselectTeleOp = "ExampleTeleOp")
public class RH_Simple_28 extends LinearOpMode {

    private Follower follower;

    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    private LauncherSubsystem launcher;
    private HiveVision hiveVision;
    private NeoDriver LED;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.6, 9, 90);
    private final Pose point1 = poseFactory.of(27, 47, 0);

    private final Pose cp_reverse_path1 = poseFactory.of(56.6, 23, 0);
    private final Pose point2 = poseFactory.of(16, 47, 0);

    private final Pose park_start = poseFactory.of(60, 9, 90);
    private final Pose park = poseFactory.of(13, 92, 0);

    // Autonomous routine
    public Command autoRoutine() {
        // Initialise subsystems
        intake = new IntakeSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        launcher = new LauncherSubsystem(hardwareMap);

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
//                        intake.stingerOut(),
                        intake.runForward(),
                        waitMs(2000),


                        follow(follower, path2()),
                        waitMs(5000),

                        follow(follower, reverse_path2()),
//                        intake.stingerRetract(),
                        intake.stopCommand(),
                        follow(follower, reverse_path1()),

                        waitMs(2000),
                        feeder.feedCommand(),

                        waitMs(3000),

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

        // INDIGO = LH Auto
        // GREEN = RH Auto
        // CYAN = TeleOp
        LED = hardwareMap.get(NeoDriver.class, "led");
        LED.setPixelRangeColor(1, 6, NeoDriver.COLOR.GREEN);
        if (HiveVision.getAlliance() == HiveVision.Alliance.RED) {
            LED.setPixelColor(0, NeoDriver.COLOR.RED);
            LED.setPixelColor(7, NeoDriver.COLOR.RED);
        } else {
            LED.setPixelColor(0, NeoDriver.COLOR.BLUE);
            LED.setPixelColor(7, NeoDriver.COLOR.BLUE);
        }
        LED.show();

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

    public Path reverse_path2() {
        return Paths.line(point2, point1).linear(point2, point1);
    }

    public Path reverse_path1() {
        return Paths.curve(point1, cp_reverse_path1, start).reverseTangent();
    }

    public Path path_park() {
        return Paths.line(start, park).linear(start, park).with(Constants.foresightConfig.maxPathSpeed.at(0.6));
    }
}
