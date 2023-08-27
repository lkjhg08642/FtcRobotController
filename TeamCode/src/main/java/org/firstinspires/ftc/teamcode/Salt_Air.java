package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.drive.PenguinRobotConfig;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

@Autonomous (name = "Salt_Air")
public class Salt_Air extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        PenguinRobotConfig drive = new PenguinRobotConfig(hardwareMap);

        Pose2d startingPosition = new Pose2d(-60,60, Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence full = drive.trajectorySequenceBuilder(startingPosition)
                .lineToLinearHeading(new Pose2d(53, 60, Math.toRadians(-90)))
                .lineToLinearHeading(new Pose2d(53, -56, Math.toRadians(-90)))
                .lineToLinearHeading(new Pose2d(-68, -55, Math.toRadians(-180)))
                .lineToLinearHeading(new Pose2d(-70, 60, Math.toRadians(-180)))
                .build();


        waitForStart();

    if (opModeIsActive()){
        drive.followTrajectorySequence(full);
        }
    }
}
