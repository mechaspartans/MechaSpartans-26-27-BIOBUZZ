package org.firstinspires.ftc.teamcode;

import android.sax.StartElementListener;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp
public class TeleOp extends OpMode {
    double x1, x2, y1;

    public Util util;

    public String wantedCluster = "";

    public String team = "";

    // This is called when you press the "init" button on the driver's hub
    @Override
    public void init() {
        util = new Util();
        util.init(hardwareMap, telemetry);
    }

    // This is originally called when the "init" button is pressed on the
    // driver's hub and repeated
    @Override
    public void init_loop() {
        util.webcam.update();
        //telemetry.addData("limelight status", util.limelightStatus());
        if (gamepad1.dpad_up) {
            team = "RED";
        } else if (gamepad1.dpad_down) {
            team = "BLUE";
        }
        telemetry.addData("current chosen team", team);
        telemetry.update();
    }

    // Repeatedly runs the code inside during the start button
    @Override
    public void loop() {
        if (Math.abs(gamepad1.left_stick_y) > 0.2) {
            y1 = -gamepad1.left_stick_y;
        } else {
            y1 = 0;
        }
        if (Math.abs(gamepad1.left_stick_x) > 0.2) {
            x1 = gamepad1.left_stick_x;
        } else {
            x1 = 0;
        }
        if (Math.abs(gamepad1.right_stick_x) > 0.2) {
            x2 = gamepad1.right_stick_x;
        } else {
            x2 = 0;
        }
        if (gamepad1.dpad_up && team == "BLUE") {
            wantedCluster = "BLUE AUDIENCE";
        } else if (gamepad1.dpad_down && team == "BLUE") {
            wantedCluster = "BLUE SCORING";
        } else if (gamepad1.dpad_up && team == "RED") {
            wantedCluster = "RED AUDIENCE";
        } else if (gamepad1.dpad_down && team == "RED") {
            wantedCluster = "RED SCORING";
        }
        util.drive(y1, x1, x2);
        double totalPower=util.frontRight.getCurrent(CurrentUnit.AMPS)+
                util.backRight.getCurrent(CurrentUnit.AMPS)+
                util.frontLeft.getCurrent(CurrentUnit.AMPS)+
                util.backLeft.getCurrent(CurrentUnit.AMPS)+
                util.launcher.getCurrent(CurrentUnit.AMPS);
        if(totalPower >20) util.LED.setPosition(0.39); else
            util.LED.setPosition(0.72);
        telemetry.addData("current wanted cluster", wantedCluster);
        util.webcam.update();
        util.webcam.displayDetectionTelemetry(wantedCluster, 0);
        telemetry.update();
        // Harrison - Went in and fixed the formatting
        // of the code and removed original setPower's 9/28/26
    }
}
