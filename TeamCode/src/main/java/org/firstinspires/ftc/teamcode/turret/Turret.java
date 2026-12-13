package org.firstinspires.ftc.teamcode.turret;

import static com.pedropathing.utils.Utils.lerp;
import static com.qualcomm.robotcore.util.Range.clip;

import android.util.Size;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDController;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

public class Turret {
    double hoodMax;
    double hoodMin;

    //Launcher settings
    double maxDistance;

    //Speeds are in TPS (Ticks Per Seconds) counts
    double launcherMinSpeed;
    double launcherMaxSpeed;

    //Between 0 and 1
    double maxTurretRot;
    double minTurretRot;

    DcMotorEx flywheel;
    Servo turret;
    AnalogInput turretFourthWire;
    Servo hood;

    //No clue why I added this
    DcMotor feedMotor;
    PIDController PID;
    Telemetry telemetry;
    AprilTagProcessor processor = null;
    VisionPortal visionPortal = null;
    HardwareMap hardwareMap;

    public Turret(DcMotorEx flywheelInput, DcMotor feedMotorInput, Servo turretInput, AnalogInput turretFourthWireInput, Servo hoodInput, PIDController pid, Telemetry telemetryInput,
                  double hoodMaxInput, double hoodMinInput, double maxDistanceInput, double launcherMinSpeedInput,
                  double launcherMaxSpeedInput, double maxTurretRotInput, double minTurretRotInput, HardwareMap hwmap){
        flywheel = flywheelInput;
        feedMotor = feedMotorInput;
        turret = turretInput;
        turretFourthWire = turretFourthWireInput;
        hood = hoodInput;
        PID = pid;
        telemetry = telemetryInput;
        hoodMax = hoodMaxInput;
        hoodMin = hoodMinInput;
        maxDistance = maxDistanceInput;
        launcherMinSpeed = launcherMinSpeedInput;
        launcherMaxSpeed = launcherMaxSpeedInput;
        maxTurretRot = maxTurretRotInput;
        minTurretRot = minTurretRotInput;
        hardwareMap = hwmap;
    }

    public void Initialize(){

        processor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setLensIntrinsics(539.0239404, 539.0239404, 316.450283269, 236.364794005)
                .build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(processor)
                .setAutoStopLiveView(false)
                .enableLiveView(true)
                .setAutoStartStreamOnBuild(true)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .build();
    }

    public void FindTag(boolean launcherOn, double heading){
        if(visionPortal != null){
            Initialize();
        }
        List<AprilTagDetection> tags = processor.getDetections();

        AprilTagClusterDetection targetedDetection = null;
        for (AprilTagDetection detection : tags) {
            if ( detection instanceof AprilTagClusterDetection)
            {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                if (clusterDet.metadata != null) {
                    boolean correctColor = false;
                    boolean rightSideUp = false;

                    if(clusterDet.metadata.name.startsWith("R") && Configuration.alliance == Alliance.Red){
                        correctColor = true;
                    }
                    else if(clusterDet.metadata.name.startsWith("B") && Configuration.alliance == Alliance.Blue){
                        correctColor = true;
                    }
                    if(Math.abs(clusterDet.ftcPose.roll) < 90){
                        rightSideUp = true;
                    }
                    else{
                        rightSideUp = false;
                    }

                    if(correctColor && rightSideUp){
                        targetedDetection = clusterDet;
                        break;
                    }
                }
            }
        }
        double launcherVelocityTarget = 0;
        //Check for any tags
        if (targetedDetection == null) {
            /*
                double bearing = Math.toDegrees(Math.atan2(70 -heading, 70 - heading));
                double rel = AngleUnit.normalizeDegrees(bearing - Math.toDegrees(heading));
                turret.setPosition((int) Math.round(clip(rel, minTurretRot, maxTurretRot)));
             */
                PID.reset();
        } else {
            telemetry.addData("Targeting cluster: ", targetedDetection.metadata.name);
            hood.setPosition(lerp(hoodMax, hoodMin, targetedDetection.ftcPose.z / maxDistance));
            //Toggle launcher hardware
            if (launcherOn) {
                launcherVelocityTarget = lerp(launcherMaxSpeed, launcherMinSpeed, targetedDetection.ftcPose.z / maxDistance);
                //Only enable feed when pollen flywheel is up to speed
                //if (Math.abs(pollenTurretFlywheel.getVelocity() - launcherVelocityTarget) < launcherVelocityTolerance) {
                //    feedMotor.setPower(feedSpeed);
                //}
            } else {
                launcherVelocityTarget = 0;
            }

            //PID input for targeting
            PID.setSetPoint(0.0);
            double correction = PID.calculate(targetedDetection.ftcPose.bearing);
            turret.setPosition((int) Math.round(Range.clip((turretFourthWire.getVoltage() / 3.3) + correction, minTurretRot, maxTurretRot)));
        }
        flywheel.setVelocity(launcherVelocityTarget);
    }
}
