package org.firstinspires.ftc.teamcode;
import android.health.connect.datatypes.units.Velocity;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name="AutoBots 2: Electric Boogaloo", group="Linear OpMode")
public class TestAuto2ElectricBoogaloo extends LinearOpMode{

    TheMonarch robot = new TheMonarch();
    private ElapsedTime runtime = new ElapsedTime();
    double state_machine_start_time = -1.0f;
    double state_machine_run_time = 2.0f;

    int state_id = 0;
    boolean state_machine_busy = false;

    @Override
    public void runOpMode() {

        robot.Init(hardwareMap);
        robot.SetupZeroPowerBreaking();


        waitForStart();
        robot.Reset();
        runtime.reset();

        while (opModeIsActive()) {

            if (!state_machine_busy) {
                state_id++;

                if (state_id == 1) {
                    robot.ToggleLaunchMotor(true);

                    robot.front_left_drive.setPower(-0.4);
                    robot.front_right_drive.setPower(-0.4);
                    robot.back_left_drive.setPower(-0.4);
                    robot.back_right_drive.setPower(-0.4);

                    runtime.reset();
                    state_machine_busy = true;
                }
            }

            if (state_machine_busy) {
                double t = runtime.seconds();
                telemetry.addData("Time", runtime.seconds());

                if (t > state_machine_run_time + 15){
                    robot.front_left_drive.setPower(0);
                    robot.front_right_drive.setPower(0);
                    robot.back_left_drive.setPower(0);
                    robot.back_right_drive.setPower(0);
                    state_machine_busy = false;
                }

                else if (t > state_machine_run_time + 14){

                    robot.ToggleInjectorBar(false);
                    robot.ToggleLaunchMotor(false);
                    robot.ToggleLeftDoor(false);
                    robot.ToggleChamber(false);
                    telemetry.addData("STATUS", "6");
                    robot.front_left_drive.setPower(0.3);
                    robot.front_right_drive.setPower(-0.3);
                    robot.back_left_drive.setPower(-0.3);
                    robot.back_right_drive.setPower(0.3);
                }

                else if (t > state_machine_run_time + 12){
                    robot.ToggleChamber(true);
                    telemetry.addData("STATUS", "5");
                }

                else if (t > state_machine_run_time + 8) {

                    robot.ToggleChamber(false);
                    robot.ToggleRightDoor(true);
                    robot.ToggleLeftDoor(false);
                    telemetry.addData("STATUS", "4");
                }
                else if (t > state_machine_run_time + 6) {
                    robot.ToggleChamber(true);
                    telemetry.addData("STATUS", "3");
                }
                else if (t > state_machine_run_time + 2) {
                    robot.ToggleLeftDoor(true);
                    robot.ToggleChamber(false);
                    telemetry.addData("STATUS", "2");
                }
                else if (t > state_machine_run_time) {
                    robot.front_left_drive.setPower(0);
                    robot.front_right_drive.setPower(0);
                    robot.back_left_drive.setPower(0);
                    robot.back_right_drive.setPower(0);

                    robot.ToggleChamber(true);
                    robot.ToggleInjectorBar(true);
                    telemetry.addData("STATUS", "1");
                }
            }

            telemetry.update();
            idle();
        }
    }
}
