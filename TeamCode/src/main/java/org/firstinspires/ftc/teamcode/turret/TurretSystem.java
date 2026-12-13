package org.firstinspires.ftc.teamcode.turret;

import android.graphics.Bitmap;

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

    public void AimTurrets(List<AprilTagDetection> camData){
        if(camData == null){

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

            
        }
    }


}
