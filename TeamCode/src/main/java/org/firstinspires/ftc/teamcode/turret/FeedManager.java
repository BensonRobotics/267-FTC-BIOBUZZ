package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.hardware.DcMotor;

public class FeedManager {
    public DcMotor feedMotor;
    private final double speed = -1;
    private boolean throwing = false;
    private double throwTime;
    private boolean stopAfterThrow = false;
    public FeedManager(DcMotor ifeedMotor){
        feedMotor = ifeedMotor;
    }

    public void FeedLauncher(){
        feedMotor.setPower(speed);
    }

    public void FeedOut(){
        feedMotor.setPower(-speed);
    }

    public void Stop(){
        feedMotor.setPower(0);
    }


    public void Update(){
        if(throwing){
            if(System.currentTimeMillis() - throwTime < 100){
                feedMotor.setPower(1);
            }
            else if(System.currentTimeMillis() - throwTime >= 100 && System.currentTimeMillis() - throwTime < 200){
                feedMotor.setPower(-1);
            }
            else{
                if(!stopAfterThrow) feedMotor.setPower(speed);
                else feedMotor.setPower(0);
                throwing = false;
            }
        }
    }
    public void Throw(boolean istopAfterThrow){
        if(istopAfterThrow){
            stopAfterThrow = true;
        }
        if(throwing) return;
        throwing = true;
        throwTime = System.currentTimeMillis();
    }

}
