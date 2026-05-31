package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.gentrifiedApps.gentrifiedAppsUtil.classes.Scribe;


@TeleOp(name="Declan's Final Reckoning", group="Linear OpMode")
@Configurable
public class DeclanIsANewOpMode extends LinearOpMode {

    TheMonarch robot = new TheMonarch();

    private ElapsedTime runtime = new ElapsedTime();

    public static double kP = 0.02;   // proportional gain
    public static double kD = 0.001;   // derivative gain

    double lastError = 0;
    long lastTime = 0;
    boolean intake_active = false;
    boolean outake_active = false;
    boolean auto_door_override = false;

    boolean right_door_open = false;
    boolean left_door_open = false;
    boolean slow_mode = false;

    boolean injector_active = false;

    boolean is_chambered = false;

    boolean is_injector_reversed =false;

    private static double P = 0;
    public static double F = 0;

    double launch_time = 0;
    double chamber_opened_time = 0;

    @Override
    public void runOpMode() {

        robot.Init(hardwareMap);
        robot.SetupZeroPowerBreaking();
        // GENTRIFIED
        Scribe.getInstance().logData("TeleOp Initialized");
        waitForStart();

        Scribe.getInstance().logData("TeleOp Active");

        // to be honest, not a lot in this file could be changed

        telemetry.update();
        robot.Reset();
        runtime.reset();

        while (opModeIsActive()) {
            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;

            double yaw     =  gamepad1.right_stick_x;

            if (gamepad1.left_trigger>0.05 || gamepad2.left_trigger>0.5){ // deadzone
                telemetry.addData("AprilTag Status:", "Active");
                robot.CameraDebugData(telemetry);

                long currentTime = System.nanoTime();
                double deltaTime = (currentTime - lastTime) / 1e9; // seconds

                for (AprilTagDetection detection : robot.FetchAprilTagDetections()) {
                    if (detection.id == 20 || detection.id == 24) {

                        double error = detection.ftcPose.yaw / 30.0;
                        error = Math.max(-1.0, Math.min(1.0, error));

                        double derivative = (error - lastError) / deltaTime;
                        derivative = Math.max(-3.0, Math.min(3.0, derivative));

                        double output = (kP * error) + (kD * derivative);

                        output = Math.max(-0.4, Math.min(0.4, output));

                        yaw = output;

                        lastError = error;
                        lastTime = currentTime;
                        break;
                    }
                }
            }

            boolean is_ball_in_chamber = robot.IsBallInChamber();

            robot.TeleOpDrive(axial, lateral, yaw);

            if (gamepad1.a || gamepad1.right_trigger > 0.5){
                robot.ToggleIntake(true);
            }else{
                robot.ToggleIntake(false);
            }

            if (gamepad1.bWasPressed()){
                injector_active = !injector_active;
                is_injector_reversed = false;
                robot.ToggleInjectorBar(injector_active);
            }

            if (gamepad2.xWasPressed()){
                outake_active = !outake_active;
                robot.ToggleLaunchMotor(outake_active);
            }

            if (gamepad2.yWasPressed()){

                is_chambered = !is_chambered;
                if (is_chambered){
                    launch_time = runtime.seconds();
                }
                robot.ToggleChamber(is_chambered);


            }



            if (!is_ball_in_chamber && is_chambered && launch_time - runtime.seconds() > 1){
                is_chambered = false;
                robot.ToggleChamber(false);
            }

            if (!auto_door_override){
                if (is_ball_in_chamber && !is_chambered && left_door_open){
                    robot.ToggleLeftDoor(false);
                    left_door_open = false;
                }

                if (is_ball_in_chamber && !is_chambered && right_door_open){
                    robot.ToggleRightDoor(false);
                    right_door_open = false;
                }


            }else{
                Scribe.getInstance().logData("Door override was activated, typically this means something went very wrong");
                telemetry.addLine("DOOR OVERRIDE ACTIVE!");
            }

            if (gamepad2.dpadUpWasPressed()){
                auto_door_override = !auto_door_override;
            }


            if (gamepad1.leftStickButtonWasPressed()){
                slow_mode = !slow_mode;
                if (slow_mode){
                    robot.speedMultiplier = 0.25;
                }else{
                    robot.speedMultiplier = 1;
                }
            }

            if (gamepad2.dpadDownWasPressed()){
                is_injector_reversed = !is_injector_reversed;
                robot.ReverseInjectorBar(is_injector_reversed);
            }

            if (gamepad2.dpadRightWasPressed()){
                right_door_open = !right_door_open;
                robot.ToggleRightDoor(right_door_open);
                if (right_door_open && left_door_open){
                    robot.ToggleLeftDoor(false);
                    left_door_open = false;
                }
            }

            if (gamepad2.dpadLeftWasPressed()){
                left_door_open = !left_door_open;
                robot.ToggleLeftDoor(left_door_open);
                if (right_door_open && left_door_open){
                    robot.ToggleRightDoor(false);
                    right_door_open = false;
                }
            }

            if (gamepad2.rightBumperWasPressed()){
                left_door_open = false;
                right_door_open = false;
                is_chambered = false;
                robot.ToggleLeftDoor(false);
                robot.ToggleRightDoor(false);
                robot.ToggleChamber(false);
            }

            telemetry.addData("R", robot.he_chamber_color.GetR());
            telemetry.addData("G", robot.he_chamber_color.GetG());
            telemetry.addData("B", robot.he_chamber_color.GetB());

            telemetry.addData("Is Slow Mode:", slow_mode ? "TRUE" : "FALSE");
            telemetry.addData("Is Chambered:", robot.IsBallInChamber() ? "TRUE" : "FALSE");
            telemetry.addData("Motor RPM:", robot.launch_motor.getVelocity(AngleUnit.DEGREES)/6);

            telemetry.addData("Left Door: ", left_door_open ? "OPEN" : "CLOSED");
            telemetry.addData("Right Door: ", right_door_open ? "OPEN" : "CLOSED");

            if (is_ball_in_chamber && robot.launch_motor.getVelocity(AngleUnit.DEGREES)/6<35){
                telemetry.addLine("WARNING!! MOTOR RPM LOW!!");
            }

            // GENTRIFIED
            robot.GentUpdateLoopTimeController(telemetry);

            telemetry.update();
        }

    }
}
