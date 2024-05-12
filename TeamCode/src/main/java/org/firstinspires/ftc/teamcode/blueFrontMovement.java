package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Trajectory;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.fasterxml.jackson.databind.annotation.JsonAppend;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.util.HashMap;

@Autonomous(name = "Blue Front Movement")
public class blueFrontMovement extends LinearOpMode {
    HashMap<int[], String> coords;
    PropDetection detection;
    String model = "blue_prop";
    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive pigeonBot = new MecanumDrive(hardwareMap, new Pose2d(-63.2, -40, Math.toRadians(0)));
        coords = new HashMap<>();

        coords.put(new int[]{385, 140}, "middle"); // 385, 155
        coords.put(new int[]{50, 130}, "right"); // 80, 135
        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"), true);

        Action middle = pigeonBot.actionBuilder(pigeonBot.pose)
            .lineToX(-36)
            .lineToX(-40)
            .turn(Math.toRadians(90))
            .build();

        while (!isStopRequested() && !opModeIsActive()) {
            String position = detection.locationOfProp();
            telemetry.addData("Position during Init", position);
            telemetry.update();
        }

        String startPosition = detection.locationOfProp();
        telemetry.addData("Starting Position", startPosition);
        telemetry.update();
        waitForStart();

        if (isStopRequested()) return;
        
        Actions.runBlocking(new SequentialAction(
                middle
        ));


    }
}
