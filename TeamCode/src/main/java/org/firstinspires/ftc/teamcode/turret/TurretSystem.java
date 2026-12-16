package org.firstinspires.ftc.teamcode.turret;

import static org.firstinspires.ftc.teamcode.util.Wrap.wrap;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.TurretAimingMode;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

public class TurretSystem {
    public HardwareMap hardwareMap;
    public Telemetry telemetry;
    public DcMotorEx pollenTurretFlywheel;
    public Servo pollenTurretHood;
    public Servo pollenTurretDrive;
    public AnalogInput pollenTurretDrivePosition;
    public DcMotorEx nectarTurretFlywheel;
    public Servo nectarTurretHood;
    public Servo nectarTurretDrive;
    public AnalogInput nectarTurretDrivePosition;
    private long lastCamUpdateTime;
    private double visionOffset = 0;
    private double ftcPoseY = 0;
    private TurretAimingMode aimingMode;


    public void Initialize(HardwareMap hwMap, Telemetry tel, TurretAimingMode aim){
        hardwareMap = hwMap;
        telemetry = tel;

        pollenTurretHood = hardwareMap.get(Servo.class, "pollen_turret_hood");
        pollenTurretDrive = hardwareMap.get(Servo.class, "pollen_turret_servo");
        pollenTurretDrivePosition = hardwareMap.get(AnalogInput.class, "pollen_turret_position");

        nectarTurretDrive = hardwareMap.get(Servo.class, "nectar_turret_servo");
        nectarTurretHood = hardwareMap.get(Servo.class, "nectar_turret_hood");
        nectarTurretDrivePosition = hardwareMap.get(AnalogInput.class, "nectar_turret_position");

        nectarTurretFlywheel = hardwareMap.get(DcMotorEx.class, "nectar_turret_flywheel");
        pollenTurretFlywheel = hardwareMap.get(DcMotorEx.class, "pollen_turret_flywheel");
        
    }

    public void AimTurrets(Pose botPose, List<AprilTagDetection> camData){

        double span = TurretSystemConfig.pollenTurretAxonOnePositionVoltage
                - TurretSystemConfig.pollenTurretAxonZeroPositionVoltage;

        double pollenTurretRotDegrees = (pollenTurretDrivePosition.getVoltage() - TurretSystemConfig.pollenTurretAxonZeroPositionVoltage) / span * 350;

        Pose odoTargetPose;
        if(botPose.y() > 70){
            if(Configuration.alliance == Alliance.Blue){
                odoTargetPose = TurretSystemConfig.blueScoringHivePose;
            }
            else{
                odoTargetPose = TurretSystemConfig.redScoringHivePose;
            }
        }
        else{
            if(Configuration.alliance == Alliance.Blue){
                odoTargetPose = TurretSystemConfig.blueAudienceHivePose;
            }
            else{
                odoTargetPose = TurretSystemConfig.redAudienceHivePose;
            }
        }

        Pose pollenTurretPose = new Pose(botPose.x() + TurretSystemConfig.pollenTurretOffsetFromBot.x() * Math.cos(botPose.heading())-TurretSystemConfig.pollenTurretOffsetFromBot.y() * Math.sin(botPose.heading()), botPose.y() + TurretSystemConfig.pollenTurretOffsetFromBot.x() * Math.sin(botPose.heading()) + TurretSystemConfig.pollenTurretOffsetFromBot.y() * Math.cos(botPose.heading()));
        Pose nectarTurretPose = new Pose(botPose.x() + TurretSystemConfig.nectarTurretOffsetFromBot.x() * Math.cos(botPose.heading())-TurretSystemConfig.nectarTurretOffsetFromBot.y() * Math.sin(botPose.heading()), botPose.y() + TurretSystemConfig.nectarTurretOffsetFromBot.x() * Math.sin(botPose.heading()) + TurretSystemConfig.nectarTurretOffsetFromBot.y() * Math.cos(botPose.heading()));

        double aimPollen = Math.atan2(odoTargetPose.y() - pollenTurretPose.y(), odoTargetPose.x() - pollenTurretPose.x()) - botPose.heading();
        double aimNectar = Math.atan2(odoTargetPose.y() - nectarTurretPose.y(), odoTargetPose.x() - nectarTurretPose.x()) - botPose.heading();

        if((System.currentTimeMillis() - lastCamUpdateTime) > TurretSystemConfig.camDataExpiryTime){
            pollenTurretDrive.setPosition(wrap(Math.toDegrees(aimPollen), TurretSystemConfig.axonRotLimit) / 360);
            nectarTurretDrive.setPosition(wrap(Math.toDegrees(aimNectar), TurretSystemConfig.axonRotLimit) / 360);
        }
        else{
            double phi = Math.toRadians(pollenTurretRotDegrees + visionOffset);

            double tx = TurretSystemConfig.pollenTurretOffsetFromBot.x() + ftcPoseY * Math.cos(phi);
            double ty = TurretSystemConfig.pollenTurretOffsetFromBot.y() + ftcPoseY * Math.sin(phi);

            double nectarTurretAngle = Math.atan2(ty - TurretSystemConfig.nectarTurretOffsetFromBot.y(), tx - TurretSystemConfig.nectarTurretOffsetFromBot.x());

            pollenTurretDrive.setPosition(wrap(Math.toDegrees(aimPollen) + visionOffset, TurretSystemConfig.axonRotLimit) / 360);
            nectarTurretDrive.setPosition(wrap(Math.toDegrees(nectarTurretAngle), TurretSystemConfig.axonRotLimit) / 360);
        }


        if(camData != null){
            AprilTagClusterDetection cluster = null;
            for (AprilTagDetection detection : camData) {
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

                        if(correctColor && rightSideUp){
                            cluster = clusterDet;
                            break;
                        }
                    }
                }
            }

            if(cluster != null){
                lastCamUpdateTime = System.currentTimeMillis();
                ftcPoseY = cluster.ftcPose.y;
                visionOffset += Math.max(-4d, Math.min(4d, TurretSystemConfig.cameraErrorInfluence * (-cluster.ftcPose.bearing)));
            }
        }

    }




}
