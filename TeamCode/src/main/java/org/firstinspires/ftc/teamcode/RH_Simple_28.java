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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVision;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NeoDriver;

@Disabled
@Autonomous(name = "RH_Simple_28", group = "Autonomous", preselectTeleOp = "Example TeleOp")
public class RH_Simple_28 extends LinearOpMode {

    private Follower follower;

    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    private LauncherSubsystem launcher;
    private HiveVision hiveVision;
    private NeoDriver LED;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.6, 9, 90);
    private final Pose point1 = poseFactory.of(56.6, 20, 90);
    private final Pose point2Start = poseFactory.of(56.6, 20, 90);
    private final Pose point2 = poseFactory.of(14, 122, 90);
    private final Pose point2Control1 = poseFactory.of(15.1337, 40.7019, 0);

    // Autonomous routine
    public Command autoRoutine() {
        // Initialise subsystems
        intake = new IntakeSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        launcher = new LauncherSubsystem(hardwareMap);

        return parallel(
                launcher.runAtRpm(2000),
                sequential(
                        follow(follower, path1()),
                        waitMs(1000),
                        parallel(
                                feeder.feedCommand(),
                                intake.runForward()
                        ),
                        waitMs(4000),
                        parallel(
                                intake.stopCommand(),
                                feeder.stopCommand()
                        ),
                        follow(follower, path2()),
                        launcher.stopCommand()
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
        return Paths.curve(point2Start, point2Control1, point2).tangent();
    }
}