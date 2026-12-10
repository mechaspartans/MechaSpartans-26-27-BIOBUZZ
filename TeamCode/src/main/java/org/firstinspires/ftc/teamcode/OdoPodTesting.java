package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous
public class OdoPodTesting extends OpMode {

    public Util util;

    @Override
    public void init() {
        util = new Util();
        util.init(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        resetRuntime();
        Pose2D targetPos1 = new Pose2D(DistanceUnit.MM, 100, 0, AngleUnit.DEGREES, 90);
        util.goToPose(targetPos1, 15, telemetry, true);
    }

}
