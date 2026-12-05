package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Subsystem controlling the ball launcher.
 *
 * The launcher motor spins a flywheel; its speed determines
 * how high/far the ball is thrown.  Speed is controlled in RPM
 * using the motor's built-in velocity PID.
 */
public class LauncherSubsystem {

    /** Encoder ticks per revolution for the goBILDA 5202 with 3.7:1 gearbox. */
    public static final double TICKS_PER_REV = 28.0; // * 3.7;

    /** Default RPM when first starting the launcher. */
    public static final double START_RPM = 2075.0;

    /** RPM adjustment step per button press. */
    public static final double RPM_STEP = 50.0;

    /** Maximum allowed RPM. */
    public static final double MAX_RPM = 6000.0;

    /** Lower limit RPM for distance auto-adjustment. */
    public static final double MIN_AUTO_RPM = 1350.0;

    /** Reference distance in inches where launcher runs at MIN_AUTO_RPM. */
    public static final double BASE_DISTANCE_INCHES = 36.0;

    /** RPM increase per inch of additional distance beyond BASE_DISTANCE_INCHES. */
    public static final double RPM_PER_INCH = 15.0;

    /** Maximum RPM allowed for distance auto-adjustment. */
    public static final double MAX_AUTO_RPM = 3500.0;

    private final DcMotorEx launcherMotor;
    private double targetRpm = 0.0;

    // These public static variables can be edited live on http://192.168.43.1:8080/dash
    public static double P = 10.0;
    public static double I = 3.0;
    public static double D = 5.0;
    public static double F = 5.0;


    public LauncherSubsystem(HardwareMap hardwareMap) {
        launcherMotor = hardwareMap.get(DcMotorEx.class, "LauncherMotor");
        launcherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcherMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Launcher/PIDF: P=10.0000, I=3.0000, D=0.0000, F=0.0000
        launcherMotor.setVelocityPIDFCoefficients(140.0, 0.250, 0.0, 13.50);
    }

    // ── Low-level control ────────────────────────────────────────────────

    /** Set the target RPM and apply it to the motor. */
    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0.0, Math.min(rpm, MAX_RPM));
        applyVelocity();
    }

    /** Increment RPM by one step. If stopped, starts at START_RPM. */
    public void incrementRpm() {
        if (targetRpm == 0.0) {
            targetRpm = START_RPM;
        } else {
            targetRpm = Math.min(targetRpm + RPM_STEP, MAX_RPM);
        }
        applyVelocity();
    }

    /** Decrement RPM by one step (minimum 0). */
    public void decrementRpm() {
        targetRpm = Math.max(targetRpm - RPM_STEP, 0.0);
        applyVelocity();
    }

    /** Reset launcher to default starting RPM. */
    public void resetRpm() {
        targetRpm = START_RPM;
        applyVelocity();
    }

    /** Stop the launcher motor. */
    public void stop() {
        targetRpm = 0.0;
        launcherMotor.setVelocity(0);
    }

    /** @return current target RPM */
    public double getTargetRpm() {
        return targetRpm;
    }

    /** @return actual RPM as reported by the encoder */
    public double getActualRpm() {
        return (launcherMotor.getVelocity() * 60.0) / TICKS_PER_REV;
    }

    /** @return actual velocity in ticks/sec */
    public double getActualTicksPerSec() {
        return launcherMotor.getVelocity();
    }

    /** @return current PIDF coefficients for launcher motor velocity control */
    public PIDFCoefficients getPIDFCoefficients() {
        return launcherMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /**
     * Calculates launcher RPM based on target AprilTag distance in inches.
     * Has a lower limit of 1350 RPM (MIN_AUTO_RPM) and increases as distance increases.
     * Fallbacks to START_RPM (1350 RPM) if distance is invalid / no tag detected.
     *
     * @param distanceInches distance to AprilTag target in inches (-1 or <= 0 if not visible)
     * @return calculated target RPM
     */
    public static double calculateRpmForDistance(double distanceInches) {
        if (distanceInches <= 0) {
            return START_RPM;
        }
        if (distanceInches <= BASE_DISTANCE_INCHES) {
            return MIN_AUTO_RPM;
        }
        double calculated = MIN_AUTO_RPM + (distanceInches - BASE_DISTANCE_INCHES) * RPM_PER_INCH;
        return Math.min(calculated, MAX_AUTO_RPM);
    }

    private void applyVelocity() {
        double ticksPerSec = (targetRpm * TICKS_PER_REV) / 60.0;
        launcherMotor.setVelocity(ticksPerSec);
    }

    // ── Commands ─────────────────────────────────────────────────────────

    /**
     * Command that runs the launcher at a fixed RPM until interrupted.
     *
     * @param rpm the target RPM
     */
    public Command runAtRpm(double rpm) {
        return new CommandBuilder()
                .setStart(() -> setTargetRpm(rpm))
                .setEnd(endCondition -> stop())
                .requiring(launcherMotor);
    }

    /**
     * Command that immediately stops the launcher.
     */
    public Command stopCommand() {
        return Commands.instant(this::stop)
                .requiring(launcherMotor);
    }

    /**
     * Teleop command for D-pad RPM control with auto-distance launch:
     *
     * <ul>
     *   <li>D-Pad Up:    Auto distance-based launch speed (dynamic RPM based on AprilTag distance, min 1350 RPM)</li>
     *   <li>D-Pad Down:  Manual start at 1350 RPM when stopped; +50 RPM when running (previous D-pad Up functionality)</li>
     *   <li>D-Pad Left:  Reset to default 1350 RPM</li>
     *   <li>D-Pad Right: Stop (0 RPM)</li>
     * </ul>
     *
     * @param autoUpSupplier      D-pad up button state (triggers dynamic distance RPM)
     * @param manualDownSupplier  D-pad down button state (start at 1350 or +50 RPM)
     * @param leftSupplier        D-pad left button state (reset to 1350 RPM)
     * @param rightSupplier       D-pad right button state (stop / 0 RPM)
     * @param distanceSupplier    Supplier for live AprilTag distance in inches (-1 if not seen)
     * @return continuous teleop command
     */
    public Command teleopDpadControl(BooleanSupplier autoUpSupplier,
                                     BooleanSupplier manualDownSupplier,
                                     BooleanSupplier leftSupplier,
                                     BooleanSupplier rightSupplier,
                                     DoubleSupplier distanceSupplier,
                                     BooleanSupplier xSupplier,
                                     BooleanSupplier ySupplier
                                     ) {
        return new CommandBuilder()
                .setStart(() -> targetRpm = 0.0)
                .setExecute(new Runnable() {
                    private boolean prevDown = false;
                    private boolean prevLeft = false;
                    private boolean prevRight = false;
                    private boolean prevX = false;
                    private boolean prevY = false;

                    @Override
                    public void run() {
                        boolean autoUp = autoUpSupplier.getAsBoolean();
                        boolean down = manualDownSupplier.getAsBoolean();
                        boolean left = leftSupplier.getAsBoolean();
                        boolean right = rightSupplier.getAsBoolean();
                        boolean X = xSupplier.getAsBoolean();
                        boolean Y = ySupplier.getAsBoolean();


                        if (right && !prevRight) {
                            targetRpm = 0.0;
                        } else if (left && !prevLeft) {
                            targetRpm = START_RPM;
                        } else if (down && !prevDown) {
                            if (targetRpm == 0.0) {
                                targetRpm = START_RPM;
                            } else {
                                targetRpm = Math.min(targetRpm + RPM_STEP, MAX_RPM);
                            }
                        } else if (autoUp) {
                            double dist = (distanceSupplier != null) ? distanceSupplier.getAsDouble() : -1.0;
                            targetRpm = calculateRpmForDistance(dist);
                        } else if (X){
                            targetRpm = Math.max(targetRpm - RPM_STEP, 0);
                        } else if (Y){
                            targetRpm = Math.min(targetRpm + RPM_STEP, MAX_RPM);
                        }

                        prevDown = down;
                        prevLeft = left;
                        prevRight = right;
                        prevX = X;
                        prevY = Y;

                        applyVelocity();
                    }
                })
                .setEnd(endCondition -> stop())
                .requiring(launcherMotor);
    }

    /**
     * Overload for teleop D-pad control without distance supplier (manual mode only).
     */
    public Command teleopDpadControl(BooleanSupplier upSupplier,
                                     BooleanSupplier downSupplier,
                                     BooleanSupplier leftSupplier,
                                     BooleanSupplier rightSupplier,
                                     BooleanSupplier xSupplier,
                                     BooleanSupplier ySupplier
                                     ) {
        return teleopDpadControl(upSupplier, downSupplier, leftSupplier, rightSupplier, () -> -1.0, xSupplier,ySupplier);
    }
}
