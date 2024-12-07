package org.firstinspires.ftc.teamcode.autos;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ConstantValues;
import org.firstinspires.ftc.teamcode.drive.PigeonBotDrivetrain;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

@Autonomous(name="park (observation zone park)")
public class samplePark extends LinearOpMode {

    SimpleServo intakeAngle;
    SimpleServo claw;
    SimpleServo intakeExtension;
    SimpleServo leftArm;
    SimpleServo rightArm;
    SimpleServo wrist;

    ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        PigeonBotDrivetrain drive = new PigeonBotDrivetrain(hardwareMap);
        Pose2d startPose = new Pose2d(0, 0, 0);

        drive.setPoseEstimate(startPose);

        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        claw = new SimpleServo(hardwareMap, "claw", 0, 100);
        wrist = new SimpleServo(hardwareMap, "wrist", 0, 355);
        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);
        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);
        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
        claw.setInverted(true);
        claw.turnToAngle(ConstantValues.CLAW_CLOSED);
        intakeExtension.setInverted(true);
        intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);

        leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
        rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);

        wrist.setInverted(true);
        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);

        TrajectorySequence testSeq = drive.trajectorySequenceBuilder(startPose)
                .back(50)
                .turn(Math.toRadians(-90))
                .back(17)
                .addTemporalMarker(() -> {turnArm(ConstantValues.OUTTAKE_HIGH_BASKET);})
                .waitSeconds(30)
                .build();

        waitForStart();

        if (!isStopRequested())
            drive.followTrajectorySequence(testSeq);
    }

    public void turnArm(int angle) {
        leftArm.turnToAngle(angle);
        rightArm.turnToAngle(angle);
    }
}
