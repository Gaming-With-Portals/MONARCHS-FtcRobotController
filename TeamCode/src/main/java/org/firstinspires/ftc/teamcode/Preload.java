package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name="Preload", group="Linear OpMode")
public class Preload extends LinearOpMode {

    TheMonarch robot;

    @Override
    public void runOpMode(){
        robot = new TheMonarch();
        robot.Init(hardwareMap);
        robot.Reset();
        waitForStart();

        robot.ToggleLeftDoor(true);
        robot.ToggleIntake(true);
        robot.ToggleInjectorBar(true);

        while (opModeIsActive()){

            if (robot.IsBallInChamber()){
                robot.ToggleInjectorBar(false);
                robot.ToggleLeftDoor(false);
            }
        }

        robot.Reset();

    }

}
