package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import static com.pedropathing.ivy.commands.Commands.*;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.function.BooleanSupplier;

/**
 * Subsystem controlling the feeder ("Car Wash") and launch gate.
 *
 * Two continuous-rotation servos spin vertically to push stored balls
 * toward the launcher system.  A servo gate controls whether balls
 * can reach the launcher.
 */
public class FeederSubsystem {

    private final CRServo carWashLeft;
    private final CRServo carWashRight;
    private final Servo launchGate;

    private long engageStartTime = -1;
    public static final long FEED_DELAY_MS = 500;

    /** Gate positions */
    public static final double GATE_OPEN = 0.5;
    public static final double GATE_CLOSED = 0.95;

    public FeederSubsystem(HardwareMap hardwareMap) {
        carWashLeft = hardwareMap.get(CRServo.class, "Car Wash Left");
        carWashRight = hardwareMap.get(CRServo.class, "Car Wash Right");
        launchGate = hardwareMap.get(Servo.class, "Launch Gate");
    }

    // ── Low-level control ────────────────────────────────────────────────

    /** Run the car wash fans to push balls toward the launcher. */
    public void runCarWash() {
        carWashLeft.setPower(1.0);
        carWashRight.setPower(-1.0);
    }

    public void runCarWashBackwards() {
        carWashLeft.setPower(1.0);
        carWashRight.setPower(-1.0);
    }

    /** Stop the car wash fans. */
    public void stopCarWash() {
        carWashLeft.setPower(0.0);
        carWashRight.setPower(0.0);
    }

    /** Open the launch gate (allow balls through). */
    public void openGate() {
        launchGate.setPosition(GATE_OPEN);
    }

    /** Close the launch gate (block balls). */
    public void closeGate() {
        launchGate.setPosition(GATE_CLOSED);
    }

    /**
     * Engage the full feeder with non-blocking delay: open gate immediately,
     * then start car wash after 500 ms.
     */
    public void engage() {
        openGate();
        waitMs(500);
        if (engageStartTime < 0) {
            engageStartTime = System.currentTimeMillis();
        }
        if (System.currentTimeMillis() - engageStartTime >= FEED_DELAY_MS) {
            runCarWash();
        } else {
            stopCarWash();
        }
    }

    /**
     * Disengage the full feeder: close gate + stop car wash, and reset timer.
     */
    public void disengage() {
        closeGate();
        stopCarWash();
        engageStartTime = -1;
    }

    public void reverse(){
        closeGate();
        runCarWashBackwards();
        engageStartTime = -1;
    }

    // ── Commands ─────────────────────────────────────────────────────────

    /**
     * Command that engages the feeder (gate open, car wash running after 500ms delay)
     * until interrupted.
     */
    public Command feedCommand() {
        return sequential(
                Commands.instant(this::openGate),
                Commands.waitMs(FEED_DELAY_MS),
                Commands.instant(this::runCarWash)
        ).requiring(carWashLeft, carWashRight, launchGate);
    }

    /**
     * Command that immediately disengages the feeder.
     */
    public Command stopCommand() {
        return Commands.instant(this::disengage)
                .requiring(carWashLeft, carWashRight, launchGate);
    }

    /**
     * Teleop command: hold a button to feed, release to stop.
     *
     * @param feedButtonSupplier supplies the current state of the feed button
     * @param reverseButtonSupplier supplies the current state of the reverse feed button
     * @return a continuous command suitable for scheduling during teleop
     */
    public Command teleopHoldToFeed(BooleanSupplier feedButtonSupplier,
                                    BooleanSupplier reverseButtonSupplier) {
        return Commands.infinite(() -> {
            if (feedButtonSupplier.getAsBoolean()) {
                engage();
            } else if (reverseButtonSupplier.getAsBoolean()) {
                reverse();
            } else {
                disengage();
            }
        })
                .setEnd(endCondition -> disengage())
                .requiring(carWashLeft, carWashRight, launchGate);
    }
}
