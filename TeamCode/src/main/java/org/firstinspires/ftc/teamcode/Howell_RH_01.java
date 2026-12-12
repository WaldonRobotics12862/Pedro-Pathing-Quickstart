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
import org.firstinspires.ftc.teamcode.subsystems.NeoDriver;

@Autonomous(name = "Howell_RH_01", group = "Autonomous", preselectTeleOp = "Example TeleOp")
public class Howell_RH_01 extends LinearOpMode {

    private Follower follower;

    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    private LauncherSubsystem launcher;
    private NeoDriver LED;


    private HiveVision hiveVision;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59, 9, 90);
    private final Pose point1 = poseFactory.of(27, 47, 0); // line-up to get the pollen
    private final Pose point2 = poseFactory.of(13, 47, 0); // extract the pollen
    private final Pose point3 = poseFactory.of(27, 47, 0); // back out after picking up pollen
    private final Pose point4a = poseFactory.of(60,15,90);
    private final Pose point4 = poseFactory.of(60, 9, 90); // copy of start, can be changed for tuning the behavior
    private final Pose cp_path4 = poseFactory.of(60, 23, 0); // control point to get us around the hive

    private final Pose park = poseFactory.of(14, 92, 180); // parking location
    private final Pose cp_park = poseFactory.of(15.1337, 40.7019, 0); // parking control point to get us around the hive

    // Autonomous routine
    public Command autoRoutine() {
        // Initialise subsystems
        intake = new IntakeSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        launcher = new LauncherSubsystem(hardwareMap);
        hiveVision = new HiveVision(hardwareMap, "Webcam 1");

        return race(
                launcher.runAtRpm(2025),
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
                        waitMs(1000),

                        race(
                            sequential(
                                    follow(follower, path2().with(Constants.foresightConfig.maxPathSpeed.at(0.2))),
                                    waitMs(5000)
                            ),
                            waitMs(6000)
                        ),
                        follow(follower, path3()),
                        intake.stingerRetract(),
                        intake.stopCommand(),
/**
 * The single follower line below is used if we just want to quickly pick-up and then park
 */
//                        follow(follower, quickParkPath())

/**
 * The rest of the code will go back to the start, wait for a hive tip and launch or it will just go park
 */
                        follow(follower, path4a()),
                        waitMs(200),
                        follow(follower, path4().with(Constants.foresightConfig.maxPathSpeed.at(0.2))),
                        //wait for Hive to tip
                        race(
                            sequential(
                                hiveVision.waitForHiveGroupA(),
                                feeder.feedCommand(),
                                waitMs(4000)
                            ),
                            waitMs(10000)
                        ),
                        feeder.stopCommand(),
                        follow(follower, path_to_park())
                )
        );
    }

    @Override
    public void runOpMode() {
        // INDIGO = LH Auto
        // GREEN = RH Auto
        // CYAN = TeleOp
        LED = hardwareMap.get(NeoDriver.class, "led");
        LED.setPixelRangeColor(2, 4, NeoDriver.COLOR.GREEN);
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

    public Path path2() { return Paths.line(point1, point2).reverseTangent(); }

    public Path path3() { return Paths.line(point2, point3).linear(point2, point3); }

    public Path path4a() { return Paths.curve(point3, cp_path4, point4a).reverseTangent(); }

    public Path path4(){ return Paths.line(point4a,point4).linear(point4a, point4); }

    public Path path_to_park() { return Paths.curve(point4, cp_park, park).tangent(); }
    public Path quickParkPath() { return Paths.line(point3, park).constant(point3); }
}
