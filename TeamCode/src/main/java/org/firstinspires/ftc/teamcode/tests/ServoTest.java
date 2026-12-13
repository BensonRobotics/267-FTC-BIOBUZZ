package org.firstinspires.ftc.teamcode.tests;

import android.os.Environment;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import java.io.FileWriter;
import java.io.IOException;
@TeleOp
public class ServoTest extends LinearOpMode {
    AnalogInput feedback;
    Servo servo;
    double movementMult = 1;
    @Override
    public void runOpMode(){
        servo = hardwareMap.get(Servo.class, "servo");
        feedback = hardwareMap.get(AnalogInput.class, "positional_feedback");
        waitForStart();
        servo.setPosition(1.0);

        while(opModeIsActive()){
            telemetry.addLine("Test servo voltage feedback: " + (feedback.getVoltage()) + "v");

            if(Math.abs(feedback.getVoltage() / 3 - servo.getPosition()) < 0.1){
                servo.setPosition(servo.getPosition() + 1 * movementMult);
                if(servo.getPosition() == 1 || servo.getPosition() == 0){
                    movementMult = -movementMult;

                }

            }


            telemetry.update();
        }
    }
}
