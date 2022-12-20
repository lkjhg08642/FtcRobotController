package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.drive.PenguinRobotConfig;

@Autonomous(name="1 testrun auto")
public class testRunAuto extends LinearOpMode {
    public void runOpMode() {
        PenguinRobotConfig drive = new PenguinRobotConfig(hardwareMap);
        waitForStart();
        if (isStopRequested()) return;

        //Starting Position
        Pose2d startPose = new Pose2d(-66, -38.75, Math.toRadians(270));
        drive.setPoseEstimate(startPose);

        //setting up trajectory 1
        Trajectory toHigh1 = drive.trajectoryBuilder(startPose)
                .splineToLinearHeading(new Pose2d(-60, -12), Math.toRadians(270))
                .build();

        Trajectory toHigh2 = drive.trajectoryBuilder(toHigh1.end())
                .lineToLinearHeading(new Pose2d(-15,-10, Math.toRadians(310)))
                .build();

        Trajectory toHigh3 = drive.trajectoryBuilder(toHigh2.end())
                .back(5)
                .build();

        drive.followTrajectory(toHigh1);
        drive.followTrajectory(toHigh2);
    }
}
