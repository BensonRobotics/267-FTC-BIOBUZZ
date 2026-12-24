package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.tuning.BotConstants;
import org.firstinspires.ftc.teamcode.util.FeedMState;

public class FeedManager {
    public DcMotor feedMotor;
    private final double speed = BotConstants.feedSpeed;
    private double throwTime;
    private FeedMState state = FeedMState.STOPPED;
    public FeedManager(DcMotor ifeedMotor){
        feedMotor = ifeedMotor;
    }

    public void FeedLauncher(){
        state = FeedMState.TOWARDS_LAUNCHER;
    }

    public void FeedOut(){
        state = FeedMState.AWAY_LAUNCHER;
    }

    public void Stop(){
        state = FeedMState.STOPPED;
    }


    public void Update(){
        switch (state) {
            case STOPPED:
                feedMotor.setPower(0);
                break;
            case TOWARDS_LAUNCHER:
                feedMotor.setPower(speed);
                break;
            case AWAY_LAUNCHER:
                feedMotor.setPower(-speed);
                break;
            case THROWING:
                if(System.currentTimeMillis() - throwTime < 100){
                    feedMotor.setPower(1);
                }
                else if(System.currentTimeMillis() - throwTime >= 100 && System.currentTimeMillis() - throwTime < 200){
                    feedMotor.setPower(-1);
                }
                else{
                    state = FeedMState.TOWARDS_LAUNCHER;
                }
                break;
        }
    }
    public void Throw(){
        if(state == FeedMState.THROWING) return;
        state = FeedMState.THROWING;
        throwTime = System.currentTimeMillis();
    }

}
