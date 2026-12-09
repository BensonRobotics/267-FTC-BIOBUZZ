package org.firstinspires.ftc.teamcode.tests;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@TeleOp
public class VisionPortalTest extends LinearOpMode {
    @Override
    public void runOpMode(){
        AprilTagProcessor tagProcessor;
        tagProcessor = AprilTagProcessor.easyCreateWithDefaults();
        VisionPortal vPortal;
        vPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(tagProcessor)
                .setAutoStopLiveView(false)
                .enableLiveView(true)
                .setAutoStartStreamOnBuild(true)
                .setCameraResolution(new Size(1280, 800))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .build();

        waitForStart();

        while(opModeIsActive()){
            telemetry.addLine("Camera state: " + vPortal.getCameraState().toString());
            telemetry.addLine("Camera FPS: " + vPortal.getFps());

            telemetry.update();
        }
    }
}
