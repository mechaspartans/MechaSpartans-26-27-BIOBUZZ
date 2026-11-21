package org.firstinspires.ftc.teamcode;

import static android.service.autofill.Validators.or;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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
    public CRServo windmillServo;
    public CRServo leftIntakeServo;
    public CRServo rightIntakeServo;
    public Limelight3A limelight;
    public AprilTagWebcam webcam;
    public GoBildaPinpointDriver pinpoint;

    public double drive = 0;
    public double turn = 0;
    public double strafe = 0;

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
        double fR = forward - strafe - turn;
        double bR = -forward - strafe + turn;
        double fL = -forward + strafe - turn;
        double bL = -forward - strafe - turn;

        frontRight.setPower(fR);
        backRight.setPower(bR);
        frontLeft.setPower(fL);
        backLeft.setPower(bL);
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
        windmillServo = hwMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hwMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hwMap.get(CRServo.class, "right_intake_servo");
    }

    public void initSensors() {

    }

    public void initCamera(Telemetry telemetry) {
        /*limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.start();
        // 0 = april, 1 = blue, 2 = red, 3 = yellow
        limelight.pipelineSwitch(0);*/
        webcam = new AprilTagWebcam();
        webcam.init(hwMap, telemetry);
    }

    public void initOdos() {
        pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        pinpoint.resetPosAndIMU();
        Pose2D startingPosition = new Pose2D(DistanceUnit.MM, -923.925, 1601.47, AngleUnit.DEGREES, 0);
        pinpoint.setPosition(startingPosition);
    }

    public boolean limelightStatus() {
        return limelight.isConnected();
    }

    public void driveFieldCentric(double gamepadXPow, double gamepadYPow, double gamepadRotPow, double robotHeading){

        double gamepadTheta = Math.atan2(gamepadYPow, gamepadXPow) - Math.PI/2;
        double velocity = Math.sqrt(Math.pow(gamepadXPow, 2) + Math.pow(gamepadYPow, 2));
        double diffTheta = gamepadTheta + Math.toRadians(robotHeading);
        double rotpow = gamepadRotPow;

        double v1 = velocity * Math.sin(diffTheta + Math.PI/4) - rotpow; // leftfront
        double v2 = velocity * Math.cos(diffTheta + Math.PI/4) + rotpow; // rightfront
        double v3 = velocity * Math.cos(diffTheta + Math.PI/4) - rotpow; // leftrear
        double v4 = velocity * Math.sin(diffTheta + Math.PI/4) + rotpow; // rightrear

        if (gamepadXPow > 0.3) {
            frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
            backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        } else if (gamepadXPow < -0.3) {
            frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
            backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
            backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        frontLeft.setPower(v1);
        backLeft.setPower(v3);
        frontRight.setPower(v2);
        backRight.setPower(v4);

    }

    public void goToPose(Pose2D targetPos, double threshold, Telemetry telemetry) {
        pinpoint.update();

        Pose2D currentPos = pinpoint.getPosition();
        double xPos = currentPos.getX(DistanceUnit.MM);
        double yPos = currentPos.getY(DistanceUnit.MM);
        double thetaPos = currentPos.getHeading(AngleUnit.DEGREES);

        // Target Data
        double xTarget = targetPos.getX(DistanceUnit.MM);
        double yTarget = targetPos.getY(DistanceUnit.MM);
        double thetaTarget = targetPos.getHeading(AngleUnit.DEGREES);

        drive = 0;
        strafe = 0;
        turn = 0;

        while (getPoseDistance(currentPos, targetPos) > threshold) {
            // Compute Differences
            double xError = xPos - xTarget;
            double yError = yPos - yTarget;
            double yawError = thetaPos - thetaTarget;

            drive = Range.clip(xError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
            strafe = Range.clip(yError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);
            turn = Range.clip(yawError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);

            drive(drive, strafe, turn);

            pinpointTelemetry(telemetry);
        }

        drive(0, 0, 0);

    }

    private double getPoseDistance(Pose2D pos1, Pose2D pos2) {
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

        telemetry.addData("Position", pinpoint.getPosition());
        telemetry.addData("X offset", pinpoint.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", pinpoint.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", pinpoint.getDeviceVersion());
        telemetry.addData("Heading Scalar", pinpoint.getYawScalar());
        telemetry.update();

    }

    /* void launch (){
    if (gamepad1.right_bumper) {
      launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
      telemetry.addData("Launcher", launcher.getVelocity());
    } else {
      launcher.setVelocity(0);
    } this all will most likely not work. */
}

