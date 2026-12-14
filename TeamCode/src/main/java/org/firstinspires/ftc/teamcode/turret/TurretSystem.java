package org.firstinspires.ftc.teamcode.turret;

import static org.firstinspires.ftc.teamcode.util.Wrap.wrap;

import android.graphics.Bitmap;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.teamcode.util.Wrap;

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

    public void AimTurrets(Pose botPose, List<AprilTagDetection> camData){

        double pollenTurretRotDegrees = (pollenTurretDrivePosition.getVoltage() / pollenTurretDrivePosition.getMaxVoltage()) * 360;
        double nectarTurretRotDegrees = (nectarTurretDrivePosition.getVoltage() / nectarTurretDrivePosition.getMaxVoltage()) * 360;
        Pose odoTargetPose = null;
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

        if(camData == null){
            if((System.nanoTime() - lastCamUpdateTime) / 1_000_000.0 > 500){
                pollenTurretDrive.setPosition(wrap(Math.toDegrees(aimPollen), TurretSystemConfig.axonRotLimit) / 360);
                nectarTurretDrive.setPosition(wrap(Math.toDegrees(aimNectar), TurretSystemConfig.axonRotLimit) / 360);
            }
        }
        else{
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

            if(cluster == null) {
                if((System.nanoTime() - lastCamUpdateTime) / 1_000_000.0 > 500){
                    pollenTurretDrive.setPosition(wrap(Math.toDegrees(aimPollen), TurretSystemConfig.axonRotLimit) / 360);
                    nectarTurretDrive.setPosition(wrap(Math.toDegrees(aimNectar), TurretSystemConfig.axonRotLimit) / 360);
                }
            }
            else{
                lastCamUpdateTime = System.nanoTime();

                double err = -cluster.ftcPose.bearing;
                err = Math.max(-2d, Math.min(2d, err));

                double errInfluence = Math.abs(pollenTurretDrive.getPosition() - pollenTurretRotDegrees);
                double phi = pollenTurretRotDegrees - (err * errInfluence);

                double tx = TurretSystemConfig.pollenTurretOffsetFromBot.x() + cluster.ftcPose.y * Math.cos(phi);
                double ty = TurretSystemConfig.pollenTurretOffsetFromBot.y() + cluster.ftcPose.y * Math.sin(phi);

                double nectarTurretAngle = Math.atan2(ty - TurretSystemConfig.nectarTurretOffsetFromBot.y(), tx - TurretSystemConfig.nectarTurretOffsetFromBot.x());

                pollenTurretDrive.setPosition(wrap(Math.toDegrees(aimPollen) + (err * errInfluence), TurretSystemConfig.axonRotLimit) / 360);
                nectarTurretDrive.setPosition(wrap(nectarTurretAngle, TurretSystemConfig.axonRotLimit) / 360);
            }
        }

    }


}
