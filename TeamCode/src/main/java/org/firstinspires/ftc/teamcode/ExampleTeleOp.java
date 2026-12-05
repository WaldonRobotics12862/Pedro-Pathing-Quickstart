    package org.firstinspires.ftc.teamcode;

    import static com.pedropathing.ivy.Scheduler.schedule;
    import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVision;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;

import com.acmerobotics.dashboard.FtcDashboard;

import java.util.Locale;

        private Follower follower;
        private SparkFunOTOS otos;

        // Subsystems
        private IntakeSubsystem intake;
        private FeederSubsystem feeder;
        private LauncherSubsystem launcher;



    // Subsystems
    private IntakeSubsystem intake;
    private FeederSubsystem feeder;
    private LauncherSubsystem launcher;
    private HiveVision hiveVision;

    // Logger
    private FtcDashboard dashboard;
    private TelemetryPacket packet;

    @Override
    public void init() {
        dashboard = FtcDashboard.getInstance();
        packet = new TelemetryPacket();
        Scheduler.reset();




        // Forward all telemetry to FTC Dashboard and AdvantageScope
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

            follower = Constants.create(hardwareMap);
            otos = hardwareMap.get(SparkFunOTOS.class, "otos");

        // Initialise subsystems
        intake = new IntakeSubsystem(hardwareMap);
        feeder = new FeederSubsystem(hardwareMap);
        launcher = new LauncherSubsystem(hardwareMap);
        hiveVision = new HiveVision(hardwareMap, "Webcam 1");

        // Schedule continuous TeleOp commands with Ivy
        schedule(
                runDrive(),
                intake.teleopToggle(() -> gamepad2.a, () -> gamepad2.b),
                launcher.teleopDpadControl(
                        () -> gamepad2.dpad_up,    // Dynamic distance-based launcher RPM
                        () -> gamepad2.dpad_down,  // Manual start/increment (+50 RPM, previously dpad_up)
                        () -> gamepad2.dpad_left,  // Reset to default 1350 RPM
                        () -> gamepad2.dpad_right, // Stop (0 RPM)
                        () -> hiveVision.getDistanceToTarget(hiveVision.getAlliance())
                ),
                feeder.teleopHoldToFeed(() -> gamepad2.left_bumper)
        );
    }

    @Override
    public void loop() {
        packet = new TelemetryPacket();
        Scheduler.execute();

        HiveVision.Alliance alliance = hiveVision.getAlliance();
        double targetDistance = hiveVision.getDistanceToTarget(alliance);

        // Add custom robot data to FTC Dashboard packet
        packet.put("Intake/Power", intake.getPower());
        packet.put("Launcher/Target RPM", launcher.getTargetRpm());
        packet.put("Launcher/Actual RPM", launcher.getActualRpm());
        packet.put("Launcher/Actual TicksPerSec", launcher.getActualTicksPerSec());
        packet.put("Vision/Alliance", alliance.name());
        packet.put("Vision/Magnet Detected", hiveVision.isMagnetDetected());
        packet.put("Vision/Target Distance In", targetDistance);

        // Subsystem telemetry (numeric values for AdvantageScope line graph plotting)
        telemetry.addData("Intake/Power", intake.getPower());
        telemetry.addData("Launcher/Target RPM", launcher.getTargetRpm());
        telemetry.addData("Launcher/Actual RPM", launcher.getActualRpm());
        telemetry.addData("Launcher/Actual TicksPerSec", launcher.getActualTicksPerSec());
        telemetry.addData("Vision/Alliance", alliance);
        telemetry.addData("Vision/Magnet Detected", hiveVision.isMagnetDetected());
        telemetry.addData("Vision/Target Distance (in)", targetDistance > 0 ? String.format(Locale.US, "%.2f", targetDistance) : "None Seen");

        dashboard.sendTelemetryPacket(packet);

        // Robot pose telemetry (for AdvantageScope 2D/3D field visualization)
        if (follower != null && follower.pose() != null) {
            telemetry.addData("Robot/X", follower.pose().x());
            telemetry.addData("Robot/Y", follower.pose().y());
            telemetry.addData("Robot/Heading Deg", Math.toDegrees(follower.pose().heading()));
        }

        @Override
        public void loop() {
            packet = new TelemetryPacket();
            Scheduler.execute();

    @Override
    public void stop() {
        if (hiveVision != null) {
            hiveVision.close();
        }
    }

    private Command runDrive() {
        return infinite(() -> {
            if (gamepad1.a) {
                otos.calibrateImu();
            }

            telemetry.update();
        }

        private Command runDrive() {
            return infinite(() -> {
                if (gamepad1.a) {
                    Pose currentPose = follower.pose();
                    follower.setPose(new Pose(currentPose.x(),currentPose.y(),0));
                }

                DrivePowers powers = ManualDrive.fieldCentric(
                        -gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        follower.pose().heading()
                );
                follower.manual(powers);
                follower.update();
            }).requiring(follower);
        }
    }
