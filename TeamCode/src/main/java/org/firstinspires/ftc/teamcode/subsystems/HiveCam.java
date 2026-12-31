package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class HiveCam {
    WebcamName webcam;
    AprilTagProcessor aprilTag;
    VisionPortal portal;
    public HiveCam(HardwareMap hardwareMap){
        webcam = hardwareMap.get(WebcamName.class, "camera");
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        portal = VisionPortal.easyCreateWithDefaults(webcam, aprilTag);
    }
    public void update(boolean isRed){
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (!(detection instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            String name = cluster.metadata.name;
            if(!name.startsWith(isRed ? "R" : "B")) continue;
            boolean raised = Math.abs(detection.ftcPose.roll) < 90;
            boolean isFarCell = name.contains("SCORING");
            ConditionSaver.farHiveUp = raised == isFarCell;
        }
    }
    public boolean isFarUp() {
        return ConditionSaver.farHiveUp;
    }
    public void close() {
        portal.close();
    }
}
