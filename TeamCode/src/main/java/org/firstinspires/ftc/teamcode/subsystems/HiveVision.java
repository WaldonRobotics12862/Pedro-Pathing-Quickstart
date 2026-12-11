package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.waitUntil;

import android.util.Size;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;
import java.util.HashSet;
import java.util.Set;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import com.acmerobotics.dashboard.FtcDashboard;


public class HiveVision {

    public enum Alliance {
        RED,
        BLUE
    }

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private static DigitalChannel allianceSensor;
    private NeoDriver LED;

    private long lastTargetSeenTime = 0;
    private static final long TARGET_DEBOUNCE_MS = 300;
    private boolean lastLedTargetState = false;

    private final Set<String> groupAClusterNames = new HashSet<>();
    private final Set<String> groupBClusterNames = new HashSet<>();
    private final Set<String> redClusterNames = new HashSet<>();
    private final Set<String> blueClusterNames = new HashSet<>();

    private String lastDetectedClusterName = "";
    private int lastPercentFound = 0;

    public HiveVision(HardwareMap hardwareMap, String webcamName) {
        try {
            allianceSensor = hardwareMap.get(DigitalChannel.class, "mag");
            allianceSensor.setMode(DigitalChannel.Mode.INPUT);
        } catch (Exception e) {
            allianceSensor = null;
        }

        LED = hardwareMap.get(NeoDriver.class, "led");

        AprilTagLibrary gameLibrary = AprilTagGameDatabase.getCurrentGameTagLibrary();

        // Group A & B clusters
        addClusterNameForTag(gameLibrary, 34, groupAClusterNames);
        addClusterNameForTag(gameLibrary, 42, groupAClusterNames);
        addClusterNameForTag(gameLibrary, 30, groupBClusterNames);
        addClusterNameForTag(gameLibrary, 38, groupBClusterNames);

        // Red alliance clusters (30-33: Red Scoring, 34-37: Red Audience)
        addClusterNameForTag(gameLibrary, 30, redClusterNames);
        addClusterNameForTag(gameLibrary, 34, redClusterNames);

        // Blue alliance clusters (38-41: Blue Audience, 42-45: Blue Scoring)
        addClusterNameForTag(gameLibrary, 38, blueClusterNames);
        addClusterNameForTag(gameLibrary, 42, blueClusterNames);

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(gameLibrary)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, webcamName))
                .setCameraResolution(new Size(640, 480)) // C270 pre-calibrated resolution
                .addProcessor(aprilTag)
                .enableLiveView(true)
                .build();

        FtcDashboard.getInstance().startCameraStream(
                visionPortal,
                1
        );
    }

    /**
     * Determines current alliance using the active-low magnetic alliance sensor.
     *
     * @return Alliance.BLUE if a magnet is detected ({@code getState() == false}),
     *         Alliance.RED when no magnet is detected ({@code getState() == true}).
     */
    public static Alliance getAlliance() {
        return isMagnetDetected() ? Alliance.BLUE : Alliance.RED;
    }

    /**
     * Returns whether the active-low magnetic sensor detects a magnet on the alliance marker.
     *
     * @return {@code true} when a magnet is detected ({@code getState() == false}),
     *         {@code false} otherwise.
     */
    public static boolean isMagnetDetected() {
        return allianceSensor != null && !allianceSensor.getState();
    }

    /**
     * Gets the distance in inches to the nearest visible target AprilTag / Cluster for the given alliance.
     *
     * @param alliance target alliance to look for
     * @return distance in inches, or -1.0 if no target tag is detected
     */
    public double getDistanceToTarget(Alliance alliance) {
        Set<String> targetClusters = (alliance == Alliance.RED) ? redClusterNames : blueClusterNames;
        double closestDistance = -1.0;

        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection.ftcPose != null && Math.abs(detection.ftcPose.roll) < 90.0) {
                boolean isMatch = false;

                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null && targetClusters.contains(clusterDet.metadata.name)) {
                        isMatch = true;
                    }
                } else if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;
                    if (singleDet.metadata != null) {
                        int id = singleDet.id;
                        if (alliance == Alliance.RED && id >= 30 && id <= 37) {
                            isMatch = true;
                        } else if (alliance == Alliance.BLUE && id >= 38 && id <= 45) {
                            isMatch = true;
                        }
                    }
                }

                if (isMatch) {
                    double range = detection.ftcPose.range; // distance in inches
                    if (closestDistance < 0 || range < closestDistance) {
                        closestDistance = range;
                    }
                }
            }
        }

        long currentTime = System.currentTimeMillis();
        if (closestDistance > 0) {
            lastTargetSeenTime = currentTime;
        }

        boolean targetActive = (currentTime - lastTargetSeenTime) < TARGET_DEBOUNCE_MS;

        if (targetActive != lastLedTargetState) {
            lastLedTargetState = targetActive;
            if (targetActive) {
                LED.setPixelRangeColor(1, 6, NeoDriver.COLOR.RED);
            } else {
                LED.setPixelRangeColor(1, 6, NeoDriver.COLOR.BLACK);
            }
            LED.show();
        }

        return closestDistance;
    }

    private void addClusterNameForTag(AprilTagLibrary library, int memberTagId, Set<String> targetSet) {
        AprilTagClusterMetadata clusterMeta = library.lookupCluster(memberTagId);
        if (clusterMeta != null && clusterMeta.name != null) {
            targetSet.add(clusterMeta.name);
        }
    }


    public boolean seesGroupACluster() {
        return seesAnyCluster(groupAClusterNames);
    }

    public boolean seesGroupBCluster() {
        return seesAnyCluster(groupBClusterNames);
    }

    /**
     * Checks live detections for any AprilTag Cluster matching targetClusterNames.
     * Also verifies the cell is tipped right-side-up (|roll| < 90 deg) per FTC Cluster guidelines.
     */
    public boolean seesAnyCluster(Set<String> targetClusterNames) {
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;

                if (clusterDet.metadata != null
                        && targetClusterNames.contains(clusterDet.metadata.name)
                        && Math.abs(clusterDet.ftcPose.roll) < 90.0) {
                    lastDetectedClusterName = clusterDet.metadata.name;
                    lastPercentFound = clusterDet.percentClusterFound;
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Ivy Command: Waits until the Cluster containing 34-37 or 42-45 is detected.
     * This is the Right-Hand Hive for whichever side we are starting on
     */
    public Command waitForHiveGroupA() {
        return waitUntil(() -> seesAnyCluster(groupAClusterNames));
    }

    /**
     * Ivy Command: Waits until the Cluster containing 30-33 or 38-41 is detected.
     * Thi is the Left-Hand Hive for whichever side we are starting on
     */
    public Command waitForHiveGroupB() {
        return waitUntil(() -> seesAnyCluster(groupBClusterNames));
    }

    public String getLastDetectedClusterName() {
        return lastDetectedClusterName;
    }

    public int getLastPercentFound() {
        return lastPercentFound;
    }

    public void close() {
        visionPortal.close();
    }
}
