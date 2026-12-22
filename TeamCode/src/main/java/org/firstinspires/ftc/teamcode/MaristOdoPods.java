package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayList;


@Autonomous(name = "Autonomous", group = "cheese")
//@Disabled
public class MaristOdoPods extends LinearOpMode {

    /* Declare OpMode members. */
    Util robot = new Util();

    ArrayList<Pose2D> path = new ArrayList<>();
    ArrayList<Double> delayTimes = new ArrayList<>();

    private ElapsedTime runtime = new ElapsedTime();

    // Declare fields for Odometry Pod
    GoBildaPinpointDriver odo;
    double oldTime = 0;
    double delayTime = 1;

    // Gains for P
    final double DESIRED_DISTANCE = 10.0;
    final double SPEED_GAIN = 0.015;
    final double STRAFE_GAIN = 0.05;
    final double TURN_GAIN = 0.05;

    // Max Speeds
    final double MAX_AUTO_SPEED = 0.5;
    final double MAX_AUTO_STRAFE = 0.5;
    final double MAX_AUTO_TURN = 0.5;
    final double COMMON_THRESHOLD = 25;


    @Override
    public void runOpMode() {

        /*
         * Initialize the drive system variables.
         * The init() method of the hardware class does all the work here
         */
        robot.init(hardwareMap, telemetry);
        odo = robot.pinpoint;

        /*
        Set the odometry pod positions relative to the point that the odometry computer tracks around.
        The X pod offset refers to how far sideways from the tracking point the
        X (forward) odometry pod is. Left of the center is a positive number,
        right of center is a negative number. the Y pod offset refers to how far forwards from
        the tracking point the Y (strafe) odometry pod is. forward of center is a positive number,
        backwards is a negative number.
         */
        odo.setOffsets(-155.0, -165.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1

        /*
        Set the kind of pods used by your robot. If you're using goBILDA odometry pods, select either
        the goBILDA_SWINGARM_POD, or the goBILDA_4_BAR_POD.
        If you're using another kind of odometry pod, uncomment setEncoderResolution and input the
        number of ticks per unit of your odometry pod.
         */
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        //odo.setEncoderResolution(13.26291192, DistanceUnit.MM);


        /*
        Set the direction that each of the two odometry pods count. The X (forward) pod should
        increase when you move the robot forward. And the Y (strafe) pod should increase when
        you move the robot to the left.
         */
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        /*
        Before running the robot, recalibrate the IMU. This needs to happen when the robot is stationary
        The IMU will automatically calibrate when first powered on, but recalibrating before running
        the robot is a good idea to ensure that the calibration is "good".
        resetPosAndIMU will reset the position to 0,0,0 and also recalibrate the IMU.
        This is recommended before you run your autonomous, as a bad initial calibration can cause
        an incorrect starting value for x, y, and heading.
         */
        //odo.recalibrateIMU();
        odo.resetPosAndIMU();
        while (opModeInInit() && !isStarted()) {
            odo.update();
            double odoX = odo.getPosition().getX(DistanceUnit.INCH);
            double odoY = odo.getPosition().getY(DistanceUnit.INCH);
            double odoHeading = odo.getHeading(AngleUnit.DEGREES);
            telemetry.addData("X offset", odoX);
            telemetry.addData("Y offset", odoY);
            telemetry.addData("Device Version Number:", odo.getDeviceVersion());
            telemetry.addData("Heading Scalar", odo.getYawScalar());
            telemetry.addData("Device Status", odo.getDeviceStatus());
            telemetry.addData("Device Heading", odoHeading);
            // Send telemetry message to signify robot waiting;

            if (gamepad1.aWasPressed()) {
                Pose2D currentPos = new Pose2D(DistanceUnit.INCH, odoX, odoY, AngleUnit.DEGREES, odoHeading);
                path.add(currentPos);
                delayTimes.add(delayTime);
                delayTime = 1;
                telemetry.addData("Pos Added", currentPos);
            } else if (gamepad1.bWasPressed()) {
                Pose2D shootPos = new Pose2D(DistanceUnit.INCH, 7420, 7420, AngleUnit.DEGREES, 7420);
                path.add(shootPos);
                delayTime = 1;
                delayTimes.add(delayTime);
                telemetry.addData("Shoot Pos Added", shootPos);
            } else if (gamepad1.dpadUpWasPressed()) {
                delayTime += 1;
            } else if (gamepad1.dpadDownWasPressed()) {
                delayTime -= 1;
            } else if (gamepad1.xWasPressed()) {
                int size = path.indexOf(path.size());
                Pose2D lastPos = path.get(size);
                if (lastPos.getX(DistanceUnit.INCH) == 7420) {
                    path.remove(lastPos);
                } else {
                    path.remove(lastPos);
                    delayTimes.remove(path.get(path.indexOf(path.size())));
                }
            }
            telemetry.update();
        }
        // Wait for the game to start (driver presses PLAY)
        waitForStart();
        resetRuntime();

        telemetry.update();

        // Navigate to Points on the Field
        Pose2D tipAndGoPos1 = new Pose2D(DistanceUnit.INCH, -16, 0, AngleUnit.DEGREES, 0);
        Pose2D tipAndGoPos2 = new Pose2D(DistanceUnit.INCH, -16, 50, AngleUnit.DEGREES, 0);
        if (!path.isEmpty()) {
            for (Pose2D pos : path) {
                if (pos.getX(DistanceUnit.INCH) == 7420) {
                    shootPosition();
                } else {
                    goToPose(pos, COMMON_THRESHOLD);
                }
                delay(delayTimes.get(path.indexOf(pos)).intValue());
            }
        } else {
            telemetry.addData("startPos",  "");
            telemetry.update();
            delay(2);
            robot.intake(0.5);
            robot.launch(1300, telemetry);
            delay(5);
            robot.windmill(-1);
            delay(7);
            robot.intake(0);
            robot.launch(0, telemetry);
            robot.windmill(0);
            delay(0.5);
            goToPose(tipAndGoPos1, COMMON_THRESHOLD);
            delay(0.5);
            goToPose(tipAndGoPos2, COMMON_THRESHOLD);
        }
        // Autonomous Finished
        telemetry.addData("Path", "Complete");
        telemetry.update();
        //sleep(1000);
    }
    // Sample Delay Code
    public void delay(double seconds) { // Imitates the Arduino delay function
        long ms = (long) (seconds * 1000);
        sleep(ms);
    }

    // Method to go to a Pose2D Point
    public void goToPose(Pose2D targetPos, double threshold) {

        // Current Data
        Pose2D currentPos = odo.getPosition();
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

        // TODO: Figure out Exit
        // For Now Using Threshold of distance
        while (opModeIsActive() && getPoseDistance(currentPos, targetPos) > threshold) {
            odo.update();

            currentPos = odo.getPosition();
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

            telemetry.addData("X offset", odo.getPosition().getX(DistanceUnit.INCH));
            telemetry.addData("Y offset", odo.getPosition().getY(DistanceUnit.INCH));
            telemetry.addData("Device Version Number:", odo.getDeviceVersion());
            telemetry.addData("Heading Scalar", odo.getYawScalar());
            telemetry.addData("Device Status", odo.getDeviceStatus());
            telemetry.addData("Device Heading", odo.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Drive", drive);
            telemetry.addData("Turn", turn);
            telemetry.addData("Strafe", strafe);

            robot.driveFieldCentric(strafe, drive, turn, thetaPos, telemetry);

            telemetry.update();

        }

        robot.driveFieldCentric(0, 0, 0, 0, telemetry);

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

    public void shootPosition() {
        robot.intake(0.5);
        robot.launchWithWindmills(1300, 1, telemetry);
        delay(5);
        robot.intake(0);
        robot.launchWithWindmills(0, 0, telemetry);
    }


}

