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
        Trajectory traj = drive.trajectoryBuilder(startPose)
                .splineToLinearHeading(new Pose2d(-55, -33), Math.toRadians(180))
                .build();

        drive.followTrajectory(traj);

        Trajectory traj1 = drive.trajectoryBuilder(startPose)
                .splineToSplineHeading(new Pose2d(-34, -24), Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(-34, -12), Math.toRadians(90))
                .splineToSplineHeading(new Pose2d(-16, -12, Math.toRadians(225)), Math.toRadians(180))
                .build();

        drive.followTrajectory(traj1);
    }
}
