package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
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
import org.firstinspires.ftc.teamcode.subsystems.NeoDriver;

@Autonomous(name = "Howell_LH_01", group = "Autonomous", preselectTeleOp = "Example TeleOp")
public class Howell_LH_01 extends LinearOpMode {

    private Follower follower;

    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    private LauncherSubsystem launcher;
    private NeoDriver LED;

    private HiveVision hiveVision;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60, 132, -90);

    private final Pose point1 = poseFactory.of(48, 110, -90);
    private final Pose point2 = poseFactory.of(48, 129, -70);

    private final Pose point3 = poseFactory.of(48, 110, -90);   // Copy of point 1

    private final Pose point4 = poseFactory.of(60, 132, -90);    // Copy of start

    private final Pose park = poseFactory.of(20, 121, 173.4124);
    private final Pose parkControl = poseFactory.of(46.0525, 117.2984, 0);

    // Autonomous routine
    public Command autoRoutine() {

        intake = new IntakeSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        launcher = new LauncherSubsystem(hardwareMap);
        hiveVision = new HiveVision(hardwareMap, "Webcam 1");

        // Start launcher immediately during the initial wait loop
        launcher.setTargetRpm(2025);

        int wait_count = 0;
        while (wait_count < 120) {  // waiting upto 12 seconds in this loop before giveup and straight park.
            if (hiveVision.seesGroupBCluster()) {
                break;
            }

            try {
                Thread.sleep(100);  // Waits for 100ms before next iteration.
            }
            catch(Exception ex) {
                break;
            }
            wait_count++;
        }

        if(wait_count >= 120) {
            launcher.stop();
            return sequential(
                    follow(follower, skip_to_park())
            );
        }

        return sequential(
            parallel(
                    feeder.feedCommand(),
                    intake.runForward()
            ),
            waitMs(4000),
            feeder.stopCommand(),
            follow(follower, path1()),
            intake.stingerOut(),
            feeder.feedCommand(),
            race(
                follow(follower, path2().with(Constants.foresightConfig.maxPathSpeed.at(0.2))), // backup slowly
                waitMs(10000)
            ),
            follow(follower, path3()),
            intake.stingerRetract(),
            intake.stopCommand(),
            feeder.stopCommand(),
            launcher.stopCommand(),
            follow(follower, park_from_flower())
        );
    }

    @Override
    public void runOpMode() {
        // INDIGO = LH Auto
        // GREEN = RH Auto
        // CYAN = TeleOp
        LED = hardwareMap.get(NeoDriver.class, "led");
        LED.setPixelRangeColor(2, 4, NeoDriver.COLOR.INDIGO);
        if (HiveVision.getAlliance() == HiveVision.Alliance.RED) {
            LED.setPixelColor(0, NeoDriver.COLOR.RED);
            LED.setPixelColor(1, NeoDriver.COLOR.RED);
            LED.setPixelColor(6, NeoDriver.COLOR.RED);
            LED.setPixelColor(7, NeoDriver.COLOR.RED);

        } else {
            LED.setPixelColor(0, NeoDriver.COLOR.BLUE);
            LED.setPixelColor(1, NeoDriver.COLOR.BLUE);
            LED.setPixelColor(6, NeoDriver.COLOR.BLUE);
            LED.setPixelColor(7, NeoDriver.COLOR.BLUE);
        }
        LED.show();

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
    public Path park_from_flower() { return Paths.curve(point3, parkControl, park).linear(point3,park); }
    public Path path_park() {
        return Paths.curve(point4, parkControl, park).tangent();
    }

    public Path skip_to_park() {
        return Paths.curve(start, parkControl, park).tangent();
    }
}
