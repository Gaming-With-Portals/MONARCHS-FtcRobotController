package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.gentrifiedApps.gentrifiedAppsUtil.classes.drive.DrivePowerCoefficients;
import org.gentrifiedApps.gentrifiedAppsUtil.controllers.SlowMode;
import org.gentrifiedApps.gentrifiedAppsUtil.controllers.SlowModeManager;
import org.gentrifiedApps.gentrifiedAppsUtil.controllers.SlowModeMulti;
import org.gentrifiedApps.gentrifiedAppsUtil.drive.MecanumDriver;
import org.gentrifiedApps.gentrifiedAppsUtil.looptime.LoopTimeController;

import java.util.List;

// High-Efficiency Color Sensor Wrapper,
// this COULD be replaced with LoopTimeController, but it's already decently efficient, and it works
class HEColorSensorWrapper{
    ColorSensor sensor;
    int update_timer = 0;
    int cached_value = 50;

    int r;
    int g;
    int b;
    int a;
    void Init(ColorSensor in_sensor){
        sensor = in_sensor;
    }

    void Update(){
        update_timer++;
        if (update_timer>=50){
            cached_value = sensor.argb();
            a = (cached_value >> 24) & 0xFF;
            r = (cached_value >> 16) & 0xFF;
            g = (cached_value >> 8) & 0xFF;
            b = (cached_value) & 0xFF;
            update_timer = 0;
        }


    }

    int GetR(){
        return r;
    }
    int GetG(){
        return g;
    }
    int GetB(){
        return b;
    }

}

@Configurable
public class TheMonarch {
    boolean slow_mode = false;
    DistanceSensor distance_sensor;
    DcMotor front_left_drive = null;
    DcMotor back_left_drive = null;
    DcMotor front_right_drive = null;
    DcMotor back_right_drive = null;

    DcMotorEx launch_motor = null;
    DcMotor intake_motor = null;
    DcMotor injector_motor = null;

    Servo right_door = null;
    Servo left_door = null;
    Servo chamber = null;

    VisionPortal front_camera;

    HEColorSensorWrapper he_chamber_color = new HEColorSensorWrapper();

    public static double speedMultiplier = 1.0;

    public static double launch_motor_target = 6000;
    public static double launch_motor_base = 0;

    public static double left_gate_open_angle = 0.65;
    public static double left_gate_closed_angle = 0.3;
    public static double right_gate_open_angle = 0.68;
    public static double right_gate_closed_angle = 1;

    public static double chamber_angle_unchambered = 0.6;
    public static double chamber_angle_chambered = 1;

    public PIDFCoefficients launch_motor_coefficients = new PIDFCoefficients(36, 0, 0, 13);

    ColorSensor chamber_color;

    AprilTagProcessor april_tag;

    // GENTRIFIED
    SlowModeManager slowModeMgr = null;
    LoopTimeController loopTimeController = null;
    void Init(HardwareMap hardwareMap){


        // -- MOTORS --
        // hw map
        front_left_drive = hardwareMap.get(DcMotor.class, "front_left");
        back_left_drive = hardwareMap.get(DcMotor.class, "back_left");
        front_right_drive = hardwareMap.get(DcMotor.class, "front_right");
        back_right_drive = hardwareMap.get(DcMotor.class, "back_right");
        injector_motor = hardwareMap.get(DcMotor.class, "i_2");

        intake_motor = hardwareMap.get(DcMotor.class, "intake");
        launch_motor = hardwareMap.get(DcMotorEx.class, "outake");

        chamber = hardwareMap.get(Servo.class, "chamber");

        // directions
        front_left_drive.setDirection(DcMotor.Direction.REVERSE);
        back_left_drive.setDirection(DcMotor.Direction.REVERSE);
        front_right_drive.setDirection(DcMotor.Direction.FORWARD);
        back_right_drive.setDirection(DcMotor.Direction.FORWARD);

        launch_motor.setDirection(DcMotor.Direction.FORWARD);

        launch_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launch_motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, launch_motor_coefficients);

        intake_motor.setDirection(DcMotor.Direction.REVERSE);

        injector_motor.setDirection(DcMotor.Direction.REVERSE);

        // -- SERVOS --
        right_door = hardwareMap.get(Servo.class, "r_gate"); // should probably rename this
        left_door = hardwareMap.get(Servo.class, "l_gate");

        // -- SENSORS --

        april_tag = AprilTagProcessor.easyCreateWithDefaults();
        front_camera.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"), april_tag
        );

        chamber_color = hardwareMap.get(ColorSensor.class, "c_col");
        chamber_color.enableLed(true);


        he_chamber_color.Init(chamber_color);
        // GENTRIFIED

        slowModeMgr = SlowModeManager(new SlowModeMulti(SlowMode.basic()));
        // [!] This doesn't work, not sure why, possibly because SlowMode doesn't inherit from slowModeData?
        // Kotlin isn't my wheelhouse, so I'm not sure.

        loopTimeController = new LoopTimeController();


    }

    void SetupZeroPowerBreaking(){
        back_right_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        back_left_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        front_right_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        front_left_drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    boolean IsBallInChamber(){
        he_chamber_color.Update();
        return he_chamber_color.GetR() > 4 && he_chamber_color.GetG() > 4 && he_chamber_color.GetB() > 4; // worlds most arbitrary values
    }


    void Reset(){
        ToggleRightDoor(false);
        ToggleLeftDoor(false);
        ToggleChamber(false);
    }

    void ToggleRightDoor(boolean active){
        if (!active){
            right_door.setPosition(right_gate_closed_angle);
        }else{
            right_door.setPosition(right_gate_open_angle);
        }

    }

    void ToggleChamber(boolean active){
        if (active){
            chamber.setPosition(chamber_angle_unchambered);
        }else{
            chamber.setPosition(chamber_angle_chambered);
        }
    }


    void ToggleLeftDoor(boolean active){
        if (!active){
            left_door.setPosition(left_gate_closed_angle);
        }else{
            left_door.setPosition(left_gate_open_angle);
        }

    }

    void Chamber(){

        if (launch_motor.getVelocity(AngleUnit.DEGREES)/6>4000){
            // TODO
        }
        // otherwise we shouldn't chamber because we'll miss
    }

    double speedFixup(double in) {
        return in * speedMultiplier;
    }

    void TeleOpDrive(double axial, double lateral, double yaw){
        // GENTRIFIED
        DrivePowerCoefficients d_coeff = MecanumDriver.driveMecanum((float)axial, (float)lateral, (float)yaw);
        // [!] This should probably be taking doubles or have an overload function to do so, per FTC convention

        // Avoidance is a very, very cool feature, it's too bad that our robots pose tracking is absolutely horrendous and does not work
        // a good 98% of the time, and the other 2% it's just highly inaccurate. (This is a physical issue with how I installed the Odometry Pods last season)
        slowModeMgr.apply(d_coeff);

        front_left_drive.setPower(d_coeff.getFrontLeft());
        front_right_drive.setPower(d_coeff.getFrontRight());
        back_left_drive.setPower(d_coeff.getBackLeft());
        back_right_drive.setPower(d_coeff.getBackRight());


    }

    void ToggleLaunchMotor(boolean active){
        // x*6 to convert RPM to Deg/Sec
        if (active){
            launch_motor.setVelocity(launch_motor_target*6, AngleUnit.DEGREES);
        }else{
            launch_motor.setVelocity(launch_motor_base*6, AngleUnit.DEGREES);
        }
    }

    void ToggleIntake(boolean active){
        if (active){
            intake_motor.setPower(1);
        }else{
            intake_motor.setPower(0);
        }
    }

    void ToggleInjectorBar(boolean active){
        if (active){
            injector_motor.setPower(0.5);
        }else{
            injector_motor.setPower(0);
        }
    }

    void ReverseInjectorBar(boolean active){
        if (active){
            injector_motor.setPower(-0.5);
        }else{
            injector_motor.setPower(0);
        }
    }

    List<AprilTagDetection> FetchAprilTagDetections(){
        return april_tag.getDetections();
    }

    void CameraDebugData(Telemetry telemetry){
        List<AprilTagDetection> currentDetections = april_tag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null) {
                telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            } else {
                telemetry.addLine(String.format("\n==== (ID %d) Unknown", detection.id));
                telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detection.center.x, detection.center.y));
            }
        }   // end for() loop

        // Add "key" information to telemetry
        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
        telemetry.addLine("RBE = Range, Bearing & Elevation");

    }
    // GENTRIFIED

    void GentUpdateLoopTimeController(Telemetry telemetry){
        loopTimeController.update();
        if (telemetry != null){
            loopTimeController.telemetry(telemetry);
            telemetry.update();
        }
    }


}
