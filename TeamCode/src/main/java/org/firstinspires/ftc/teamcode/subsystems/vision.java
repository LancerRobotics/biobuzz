package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.lancersBotConfig;

public class vision extends OpMode {

    private Limelight3A limelight3A;

    // TODO-change these value once CAD is done
    private double CAMERA_HEIGHT_IN = 5.0; // inches from ground to center of camera: FREEDOM UNITS RAHHHHH
    private double CAMERA_ANGLE_IN = 7.5;
    private double GOAL_HEIGHT = 70.0;
    private double distance = 0;

    @Override
    public void init(){
        // TODO-check for proper config
        limelight3A = hardwareMap.get(Limelight3A.class, lancersBotConfig.LIMELIGHT);
        limelight3A.pipelineSwitch(0);
    }

    @Override
    public void loop(){
        LLResult llResult = limelight3A.getLatestResult();

        if(llResult != null && llResult.isValid()){
            distance = getDistance(llResult.getTy());
            telemetry.addData("Distance", distance);
        }
        else {
            telemetry.addData("No Valid Target", "Found");
        }

    }

    @Override
    public void start(){
        limelight3A.start();
    }

    public double getDistance(double ty){ // target angle on y-axis
        double angleToTarget = CAMERA_ANGLE_IN + ty;
        double heightDifference = GOAL_HEIGHT - CAMERA_HEIGHT_IN;

        return heightDifference / Math.tan(Math.toRadians(angleToTarget));
    }

}
