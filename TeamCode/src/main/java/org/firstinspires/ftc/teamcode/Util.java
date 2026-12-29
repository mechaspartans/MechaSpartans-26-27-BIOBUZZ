package org.firstinspires.ftc.teamcode;

import static android.service.autofill.Validators.or;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;

// Starter Bot name: Sean Baron

public class Util {

    public HardwareMap hwMap;

    public DcMotorEx frontRight;
    public DcMotorEx backRight;
    public DcMotorEx frontLeft;
    public DcMotorEx backLeft;
    public DcMotorEx launcher;
    public DcMotor intake;
    public CRServo leftWindmillServo;
    public CRServo rightWindmillServo;
    public CRServo leftIntakeServo;
    public CRServo rightIntakeServo;
    public Servo LED;
    long pinStart = 0,releaseAt = 0;
    double pinX = 0, pinY = 0;
    public Limelight3A limelight;
    public AprilTagWebcam webcam;
    public GoBildaPinpointDriver pinpoint;

    public double drive = 0;
    public double turn = 0;
    public double strafe = 0;

    public ElapsedTime runtime = new ElapsedTime();

    final double DESIRED_DISTANCE = 10.0;
    final double SPEED_GAIN = 0.015;
    final double STRAFE_GAIN = 0.015;
    final double TURN_GAIN = 0.05;

    // Max Speeds
    final double MAX_AUTO_SPEED = 0.5;
    final double MAX_AUTO_STRAFE = 0.5;
    final double MAX_AUTO_TURN = 0.5;
    
    //public DcMotorEx launcher = null;

    // Takes 3 inputs that sets the speed for each of the
    // wheels to drive forward, strafe, and turn.
    public void drive(double forward, double strafe, double turn) {
        double fR = -forward + strafe + turn;
        double bR = -forward - strafe + turn;
        double fL = -forward + strafe - turn;
        double bL = -forward - strafe - turn;

        frontRight.setPower(fR);
        backRight.setPower(bR);
        frontLeft.setPower(fL);
        backLeft.setPower(bL);
    }

    public void launch(double velocity, Telemetry telemetry) {
        launcher.setVelocity(velocity);
        telemetry.addData("Launcher", launcher.getVelocity());
    }

    public void intake(double power) {
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    public void windmill(double power) {
        leftWindmillServo.setPower(power);
        rightWindmillServo.setPower(-power);
    }


    public void init(HardwareMap ahwMap, Telemetry telemetry) {
        hwMap = ahwMap;
        initMotors();
        initServos();
        initSensors();
        initCamera(telemetry);
        initOdos();
    }

    public void initMotors() {
        frontRight = hwMap.get(DcMotorEx.class, "fR");
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight = hwMap.get(DcMotorEx.class, "bR");
        frontLeft = hwMap.get(DcMotorEx.class, "fL");
        backLeft = hwMap.get(DcMotorEx.class, "bL");
        launcher = hwMap.get(DcMotorEx.class, "launcher");
        intake = hwMap.get(DcMotor.class, "intake");
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void initServos() {
        leftWindmillServo = hwMap.get(CRServo.class, "leftWindmillServo");
        rightWindmillServo = hwMap.get(CRServo.class, "rightWindmillServo");
        leftIntakeServo = hwMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hwMap.get(CRServo.class, "right_intake_servo");
        LED=hwMap.get(Servo.class,"LED");
        LED.setPosition(0.72);
    }
    public void pinUpdate(Telemetry telemetry) {
        double totalPower = frontRight.getCurrent(CurrentUnit.AMPS) +
                backRight.getCurrent(CurrentUnit.AMPS) +
                frontLeft.getCurrent(CurrentUnit.AMPS) +
                backLeft.getCurrent(CurrentUnit.AMPS);
        pinpoint.update();
        double X = pinpoint.getPosition().getX(DistanceUnit.INCH);
        double Y = pinpoint.getPosition().getY(DistanceUnit.INCH);
        double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        long now = System.currentTimeMillis();
        telemetry.addData("pinamps","%.1f",totalPower);
        telemetry.addData("pin speed","%.2f",speed);
        telemetry.addData("pin timer","%.2f",pinStart>0 ?(now - pinStart)/1000.0:0);
        if ((totalPower > 10||pinStart > 0)&& speed < 2) {
            if (pinStart == 0) {
                pinStart = now;
                pinX = X;
                pinY = Y;
            }
            releaseAt = 0;
            LED.setPosition(now - pinStart>2500 ? 0.28 : 0.39); //Red:Yellow
        } else if (pinStart>0){
            if(releaseAt == 0) releaseAt = now;
            if (Math.hypot(X - pinX, Y - pinY)>= 24 && now - releaseAt>= 3000) {
                pinStart = 0;
                releaseAt = 0;
                LED.setPosition(0.72); //Purple
            }
        }

    }
    public void initSensors() {

    }

    public void initCamera(Telemetry telemetry) {
        //limelight = hwMap.get(Limelight3A.class, "limelight");
        //limelight.start();
        //limelight.pipelineSwitch(0);
        webcam = new AprilTagWebcam();
        webcam.init(hwMap, telemetry);
    }

    public void initOdos() {
        pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.setOffsets(8, 6.5, DistanceUnit.INCH);

        pinpoint.resetPosAndIMU();
    }

    public void delay(double t, Boolean opModeActive) { // Imitates the Arduino delay function
        runtime.reset();
        while (opModeActive && (runtime.seconds() < t)) {
            //telemetry.addData("Path", "Leg 1: %2.5f S Elapsed", runtime.seconds());
            //telemetry.update();
        }
    }

    public void driveFieldCentric(double gamepadXPow, double gamepadYPow, double gamepadRotPow, double robotHeading, Telemetry telemetry){

        double gamepadTheta = Math.atan2(gamepadYPow, gamepadXPow) - Math.PI/2;
        double velocity = Math.sqrt(Math.pow(gamepadXPow, 2) + Math.pow(gamepadYPow, 2));
        double diffTheta = gamepadTheta + Math.toRadians(robotHeading); //tg
        double rotpow = gamepadRotPow;

        double v1 = velocity * Math.sin(diffTheta + Math.PI/4) - rotpow; // leftfront
        double v2 = velocity * Math.cos(diffTheta + Math.PI/4) + rotpow; // rightfront
        double v3 = velocity * Math.cos(diffTheta + Math.PI/4) - rotpow; // leftrear
        double v4 = velocity * Math.sin(diffTheta + Math.PI/4) + rotpow; // rightrear

        frontLeft.setPower(v3);
        backLeft.setPower(v1);
        frontRight.setPower(v2);
        backRight.setPower(v4);

        telemetry.addData("v1", v1);
        telemetry.addData("v2", v2);
        telemetry.addData("v3", v3);
        telemetry.addData("v4", v4);

    }

    public void goToPose(Pose2D targetPos, double threshold, Telemetry telemetry, Boolean opModeActive) {

        // Current Data
        Pose2D currentPos = pinpoint.getPosition();
        double xPos;
        double yPos;
        double thetaPos;

        // Target Data
        double xTarget = targetPos.getX(DistanceUnit.MM);
        double yTarget = targetPos.getY(DistanceUnit.MM);
        double thetaTarget = targetPos.getHeading(AngleUnit.DEGREES);

        double drive = 0;
        double strafe = 0;
        double turn = 0;

        while(opModeActive && getPoseDistance(currentPos, targetPos) > threshold) {
            pinpoint.update();

            currentPos = pinpoint.getPosition();
            xPos = currentPos.getX(DistanceUnit.MM);
            yPos = currentPos.getY(DistanceUnit.MM);
            thetaPos = currentPos.getHeading(AngleUnit.DEGREES);

            // Compute Differences
            double xError = xPos - xTarget;
            double yError = yPos - yTarget;
            double yawError = AngleUnit.normalizeDegrees(thetaPos - thetaTarget);

            drive = Range.clip(xError*SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
            turn = Range.clip(yawError*TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
            strafe = Range.clip(yError*STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);

            pinpointTelemetry(telemetry);
            telemetry.addData("Drive", drive);
            telemetry.addData("Turn", turn);
            telemetry.addData("Strafe", strafe);

            driveFieldCentric(strafe, drive, turn, thetaPos, telemetry);

            telemetry.update();

        }

        driveFieldCentric(0, 0, 0, 0, telemetry);

    }

    public double getPoseDistance(Pose2D pos1, Pose2D pos2) {
        double x1 = pos1.getX(DistanceUnit.MM);
        double y1 = pos1.getY(DistanceUnit.MM);
        double theta1 = pos1.getHeading(AngleUnit.DEGREES);

        double x2 = pos2.getX(DistanceUnit.MM);
        double y2 = pos2.getY(DistanceUnit.MM);
        double theta2 = pos2.getHeading(AngleUnit.DEGREES);

        double diff = Math.pow((x1-x2), 2) + Math.pow((y1-y2), 2) + Math.pow((theta1 - theta2), 2);
        double distance = Math.sqrt(diff);

        return distance;

    }

    public void pinpointTelemetry(Telemetry telemetry) {

        telemetry.addData("X offset", pinpoint.getPosition().getX(DistanceUnit.INCH));
        telemetry.addData("Y offset", pinpoint.getPosition().getY(DistanceUnit.INCH));
        telemetry.addData("Device Version Number:", pinpoint.getDeviceVersion());
        telemetry.addData("Heading Scalar", pinpoint.getYawScalar());
        telemetry.addData("Device Status", pinpoint.getDeviceStatus());
        telemetry.addData("Device Heading", pinpoint.getHeading(AngleUnit.DEGREES));

    }

    /* void launch (){
    if (gamepad1.right_bumper) {
      launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
      telemetry.addData("Launcher", launcher.getVelocity());
    } else {
      launcher.setVelocity(0);
    } this all will most likely not work. */
}

