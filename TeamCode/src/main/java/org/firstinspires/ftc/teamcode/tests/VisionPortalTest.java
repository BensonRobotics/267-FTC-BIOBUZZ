package org.firstinspires.ftc.teamcode.tests;

import android.annotation.SuppressLint;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

//Vision portal cluster detection example
@TeleOp
public class VisionPortalTest extends LinearOpMode {
    @SuppressLint("DefaultLocale")
    @Override
    public void runOpMode(){
        //Set up processor for detecting april tags, calibration values are found online.
        AprilTagProcessor tagProcessor = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setLensIntrinsics(557.4335551803805, 555.0023521956682, 320.38429951682235, 254.05760844300556)
                .build();


        //Set up vision portal
        VisionPortal vPortal;
        vPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(tagProcessor)
                .setAutoStopLiveView(false)
                .enableLiveView(true)
                .setAutoStartStreamOnBuild(true)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .build();

        while (!isStopRequested() && vPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            sleep(20);
        }
        ExposureControl exposure = vPortal.getCameraControl(ExposureControl.class);
        if (exposure.getMode() != ExposureControl.Mode.Manual) {
            exposure.setMode(ExposureControl.Mode.Manual);
            sleep(50);
        }
        exposure.setExposure(3, TimeUnit.MILLISECONDS); // try 2–15 ms
        sleep(20);
        GainControl gain = vPortal.getCameraControl(GainControl.class);
        gain.setGain(10); // try 0–150
        sleep(20);
        waitForStart();

        while(opModeIsActive()){
            telemetry.addLine("Camera state: " + vPortal.getCameraState().toString());
            telemetry.addLine("Camera FPS: " + vPortal.getFps());
            telemetry.addLine("Looking for red tags");

            //Get april tags
            List<AprilTagDetection> currentDetections = tagProcessor.getDetections();
            for (AprilTagDetection detection : currentDetections) {
                if ( detection instanceof AprilTagClusterDetection)
                {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null) {
                        telemetry.addLine();
                        telemetry.addLine("Cluster Name: " + clusterDet.metadata.name);
                        telemetry.addLine("Cluster Found: %" + clusterDet.percentClusterFound);

                        //Check if cluster is the target cluster
                        boolean correctColor = false;
                        boolean rightSideUp = false;

                        if(clusterDet.metadata.name.startsWith("R")){
                            //Detected tag cluster is red
                            telemetry.addLine("Cluster Color: Red");
                            correctColor = true;
                        }
                        else if(clusterDet.metadata.name.startsWith("B")){
                            //Detected tag cluster is blue
                            telemetry.addLine("Cluster Color: Blue");
                        }
                        if(Math.abs(clusterDet.ftcPose.roll) < 90){
                            //Detected cluster is right side up and most likely scorable
                            telemetry.addLine("Cluster Rotation: Right side up");
                            rightSideUp = true;
                        }
                        else{
                            //Detected cluster is upside down and is probably on the non scorable side of the hive
                            telemetry.addLine("Cluster Rotation: Upside down");
                            rightSideUp = false;
                        }

                        if(correctColor && rightSideUp){
                            telemetry.addLine("Cluster is probably the correct cluster to target");
                        }
                        else{
                            telemetry.addLine("Cluster is probably not the correct cluster to target");
                        }

                        //detection.ftcPose gives most of the data you need

                        //Position
                        telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));

                        //Rotation
                        telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));

                        //Stuff that's actually relevant (I think)
                        telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                    }
                }
            }

            telemetry.update();
        }
    }
}
