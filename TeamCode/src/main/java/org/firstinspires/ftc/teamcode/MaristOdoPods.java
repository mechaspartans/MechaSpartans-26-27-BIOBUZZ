package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


import java.util.Locale;


@Autonomous(name="Auto_Test_2026_ODO")
//@Disabled
public class MaristOdoPods extends LinearOpMode {

    /* Declare OpMode members. */
    Util robot = new Util();
    private ElapsedTime runtime = new ElapsedTime();

    // Declare fields for Odometry Pod
    GoBildaPinpointDriver odo;
    double oldTime = 0;

    // Gains for PID
    final double DESIRED_DISTANCE = 10.0;
    final double SPEED_GAIN = 0.015;
    final double STRAFE_GAIN = 0.015;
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
        odo.setOffsets(-180.0, 30.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1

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

        telemetry.addData("X offset", odo.getPosition().getX(DistanceUnit.MM));
        telemetry.addData("Y offset", odo.getPosition().getY(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", odo.getDeviceVersion());
        telemetry.addData("Heading Scalar", odo.getYawScalar());
        telemetry.addData("Device Status", odo.getDeviceStatus());
        telemetry.addData("Device Heading", odo.getHeading(AngleUnit.DEGREES));
        // Send telemetry message to signify robot waiting;
        telemetry.update();

        // Wait for the game to start (driver presses PLAY)
        waitForStart();
        resetRuntime();

        // Navigate to Points on the Field
        Pose2D targetPos1 = new Pose2D(DistanceUnit.MM, 1000, 0, AngleUnit.DEGREES, 0);
        Pose2D targetPos2 = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0);
        Pose2D targetPos3 = new Pose2D(DistanceUnit.MM, 0, 1000, AngleUnit.DEGREES, 0);
        Pose2D targetPos4 = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0);
        Pose2D targetPos5 = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 180);
        Pose2D targetPos6 = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0);
        // this works when placed next to flower on left hand side
        // don't know why the turning was messing it up
        Pose2D startPos = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);
        Pose2D shootPos1 = new Pose2D(DistanceUnit.INCH, 50, 0, AngleUnit.DEGREES, -90);
        Pose2D shootPos2 = new Pose2D(DistanceUnit.INCH, 50,-20, AngleUnit.DEGREES, -87);
        Pose2D endPos1 = new Pose2D(DistanceUnit.INCH, -16, 0, AngleUnit.DEGREES, 0);
        Pose2D endPos2 = new Pose2D(DistanceUnit.INCH, -16, 50, AngleUnit.DEGREES, 0);
        Pose2D endPos3 = new Pose2D(DistanceUnit.INCH, 20, -25, AngleUnit.DEGREES, 0);
        telemetry.addData("startPos", "");
        telemetry.update();
        delay(8);
        /*goToPose(startPos, COMMON_THRESHOLD);
        telemetry.addData("shootPos1", "");
        telemetry.update();
        delay(0.5);
        goToPose(shootPos1, COMMON_THRESHOLD);
        telemetry.addData("shootPos2", "");
        telemetry.update();
        delay(0.5);
        goToPose(shootPos2, COMMON_THRESHOLD);
        delay(0.5);*/
        robot.intake(0.5);
        robot.launch(1300, telemetry);
        delay(3);
        robot.windmill(1);
        delay(7);
        robot.intake(0);
        robot.launch(0, telemetry);
        robot.windmill(0);
        delay(0.5);
        goToPose(endPos1, COMMON_THRESHOLD);
        delay(0.5);
        goToPose(endPos2, COMMON_THRESHOLD);
        delay(0.5);
        //goToPose(endPos3, COMMON_THRESHOLD);

        /*telemetry.addData("targetPos1", "");
        telemetry.update();
        delay(1);
        goToPose(targetPos1, 5);
        telemetry.addData("targetPos2", "");
        telemetry.update();
        delay(1);
        goToPose(targetPos2, 5);
        telemetry.addData("targetPos3", "");
        telemetry.update();
        delay(1);
        goToPose(targetPos3, 5);
        telemetry.addData("targetPos4", "");
        telemetry.update();
        delay(1);
        goToPose(targetPos4, 5);
        telemetry.addData("targetPos5", "");
        telemetry.update();
        delay(1);
        goToPose(targetPos5, 5);
        telemetry.addData("targetPos6", "");
        telemetry.update();
        delay(1);
        goToPose(targetPos6, 5);*/


        // Autonomous Finished
        telemetry.addData("Path", "Complete");
        telemetry.update();
        //sleep(1000);
    }
    // Sample Delay Code
    // t is in seconds
    public void delay(double t) { // Imitates the Arduino delay function
        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < t)) {
            //telemetry.addData("Path", "Leg 1: %2.5f S Elapsed", runtime.seconds());
            //telemetry.update();
        }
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
        while(opModeIsActive() && getPoseDistance(currentPos, targetPos) > threshold) {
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


}

