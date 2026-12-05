package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

public class Sensors {

    private FtcDashboard dashboard;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private Telemetry telemetry;

    public boolean clusterDetected;
    public int clusterI;

    public void initCam(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        dashboard = FtcDashboard.getInstance();

        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();

        dashboard.startCameraStream(visionPortal, 0);

        telemetry.addData("Camera", "Initializing...");
        telemetry.update();
    }

    public void runCam(TelemetryPacket packet) {
        if (visionPortal == null || aprilTag == null) return;

        clusterDetected = false;   // reset every call

        telemetry.addData("Camera State", visionPortal.getCameraState());
        List<AprilTagDetection> detections = aprilTag.getDetections();
        telemetry.addData("Total Detections", detections.size());
        packet.put("Camera State", visionPortal.getCameraState().toString());
        packet.put("Total Detections", detections.size());

        int index = 0;
        for (AprilTagDetection detection : detections) {

            // Any detection counts, no ID check
            clusterI = index;
            clusterDetected = true;

            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String name = cluster.metadata != null ? cluster.metadata.name : "Unknown";
                telemetry.addData("Cluster " + index, name);
                packet.put("Cluster " + index, name);

            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                telemetry.addData("Tag " + index + " ID", tag.id);
                packet.put("Tag " + index + " ID", tag.id);
            }

            if (detection.ftcPose != null) {
                telemetry.addData("Range " + index, detection.ftcPose.range);
                telemetry.addData("Bearing " + index, detection.ftcPose.bearing);
                telemetry.addData("Yaw " + index, detection.ftcPose.yaw);
                packet.put("Range " + index, detection.ftcPose.range);
                packet.put("Bearing " + index, detection.ftcPose.bearing);
                packet.put("Yaw " + index, detection.ftcPose.yaw);
            }

            index++;
        }
    }

    public void close() {
        if (dashboard != null) {
            dashboard.stopCameraStream();
        }
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}