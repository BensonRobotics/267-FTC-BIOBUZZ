package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

@TeleOp(name = "Axon Servo Tuner")
public class ServoTest extends LinearOpMode {
    AnalogInput feedback;
    Servo servo;
    List<Double> minVolt;
    List<Double> maxVolt;
    long programStart;
    boolean testingFinished = false;
    @Override
    public void runOpMode(){
        servo = hardwareMap.get(Servo.class, "servo");
        feedback = hardwareMap.get(AnalogInput.class, "positional_feedback");
        waitForStart();
        programStart = System.currentTimeMillis();
        servo.setPosition(0.0);
        servo.setDirection(Servo.Direction.FORWARD);

        minVolt = new ArrayList<>();
        maxVolt = new ArrayList<>();
        while(opModeIsActive()){
            if(!testingFinished){
                telemetry.addLine("Testing... (Target position " + servo.getPosition() + ")");
                telemetry.addLine("Time: " + (System.currentTimeMillis() - programStart));
            }
            else{
                telemetry.addLine("Testing complete!");

                //Throw out first test (it's normally trash)
                minVolt.remove(minVolt.size() - 1);
                maxVolt.remove(maxVolt.size() - 1);

                //Average both the lists
                double minAvg = 0;
                double maxAvg = 0;

                for(int i = 0; i < minVolt.size(); i++){
                    minAvg += minVolt.get(i);
                    maxAvg += maxVolt.get(i);
                }

                //Sort lists and get medians
                Collections.sort(minVolt);
                Collections.sort(maxVolt);

                telemetry.addLine();
                telemetry.addLine("Servo min voltage average: "+ (minAvg / minVolt.size()) + "v");
                telemetry.addLine("Servo max voltage average: "+ (maxAvg / minVolt.size()) + "v");

                telemetry.addLine();
                telemetry.addLine("Servo min voltage median: " + minVolt.get(minVolt.size() / 2) + "v");
                telemetry.addLine("Servo max voltage median: " + maxVolt.get(maxVolt.size() / 2) + "v");

                //Log each individual test
                for(int i = 0; i < minVolt.size(); i++){
                    telemetry.addLine();
                    telemetry.addData("Servo test ", i);
                    telemetry.addLine("Servo min voltage: " + minVolt.get(i) + "v");
                    telemetry.addLine("Servo max voltage: " + maxVolt.get(i) + "v");
                }
            }

            //Test min value
            if(System.currentTimeMillis() > programStart + 1500 && servo.getPosition() == 0.0 & !testingFinished){
                minVolt.add(feedback.getVoltage());
                servo.setPosition(1.0);
            }
            //Test max value
            else if(System.currentTimeMillis() > programStart + 3000 && servo.getPosition() == 1.0 & !testingFinished){
                maxVolt.add(feedback.getVoltage());
                //Finish testing after 6 tests
                if(minVolt.size() > 6){
                    testingFinished = true;
                }
                else{
                    //Continue testing
                    programStart = System.currentTimeMillis();
                    servo.setPosition(0);
                }
            }
            telemetry.update();
        }
    }
}
