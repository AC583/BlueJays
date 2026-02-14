package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "BlueJaysOpMode")
public class main extends LinearOpMode {

    DcMotor frontLeft, frontRight, backLeft, backRight;
    DcMotor shooter;
    Servo servoGate, kicker;
    IMU imu;

    boolean shooterUp = false;
    boolean start = true;
    boolean test = false;


    @Override
    public void runOpMode() throws InterruptedException {

        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        shooter = hardwareMap.dcMotor.get("shooter");

        servoGate = hardwareMap.servo.get("servoGate");
        kicker = hardwareMap.servo.get("kicker");

        kicker.setPosition(0.6);

        waitForStart();
        if (isStopRequested())return;



        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);

        while(opModeIsActive()) {
            drive();
            calibrateServo(kicker);
            sleep(100);

            if (gamepad1.right_trigger > 0.5) {
                shooter.setPower(-1); // Counterclockwise (negative power)
            } else {
                shooter.setPower(0); // Stop shooter when not pressed
            }

            if (gamepad1.a) {
                if (!shooterUp) {
                    servoGate.setPosition(0.3); // Move elevator up (adjust this value based on servo range)
                    kicker.setPosition(0.35);
                    shooterUp = true;
                } else {
                    servoGate.setPosition(0); // Move elevator up (adjust this value based on servo range)
                    kicker.setPosition(0.6);
                    shooterUp = false;
                }
                // Small delay to prevent multiple toggles per press
                sleep(300); // Adjust as needed to debounce the button press
            }
        }

    }
    // servo is the servo we calibrating
    void calibrateServo(Servo servo){
        if (gamepad1.dpad_up) {
            servo.setPosition(servo.getPosition() + 0.1);
        }
        if (gamepad1.dpad_down) {
            servo.setPosition(servo.getPosition() - 0.1);
        }
        telemetry.addData("Servo Pos", servo.getPosition());
        telemetry.update();
    }
    void calibrateDriveTrain(){

        if (gamepad1.x) {
            frontLeft.setPower(0.5);
        } else if (gamepad1.y) {
            frontRight.setPower(0.5);
        } else if (gamepad1.a) {
            backLeft.setPower(0.5);
        } else if (gamepad1.b) {
            backRight.setPower(0.5);
        }
    }
    void drive() {
        double y = -gamepad1.left_stick_y; // Remember, Y stick value is reversed
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        // This button choice was made so that it is hard to hit on accident,
        // it can be freely changed based on preference.
        // The equivalent button is start on Xbox-style controllers.
        if (gamepad1.options) {
            imu.resetYaw();
        }

        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Rotate the movement direction counter to the bot's rotation
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX = rotX * 1.1;  // Counteract imperfect strafing

        // Denominator is the largest motor power (absolute value) or 1
        // This ensures all the powers maintain the same ratio,
        // but only if at least one is out of the range [-1, 1]
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower = (rotY + rotX + rx) / denominator;
        double backLeftPower = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower = (rotY + rotX - rx) / denominator;

        frontLeft.setPower(frontLeftPower);
        backLeft.setPower(backLeftPower);
        frontRight.setPower(frontRightPower);
        backRight.setPower(backRightPower);
    }
}
