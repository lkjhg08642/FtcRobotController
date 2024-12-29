//package org.firstinspires.ftc.teamcode;
//
//import com.arcrobotics.ftclib.hardware.SimpleServo;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.AnalogInput;
//import com.qualcomm.robotcore.hardware.ColorRangeSensor;
//import com.qualcomm.robotcore.hardware.ColorSensor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DistanceSensor;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.teamcode.cameraclasses.SampleDetector;
//
//import java.util.LinkedList;
//import java.util.List;
//import java.util.Queue;
//
//
//@TeleOp(name = "Prototype")
//public class protoypeTests extends OpMode {
//    private DcMotorEx leftMotor, rightMotor;
//    // Servos
//    SimpleServo intakeExtension;
//    double angle = ConstantValues.OUTTAKE_ANGLE_INIT;
//    double wristangle = ConstantValues.WRIST_ANGLE_INIT;
//
//    SimpleServo leftArm;
//    SimpleServo rightArm;
//    SimpleServo wrist;
//    DistanceSensor distance;
//    ColorSensor colorSensor;
//    ColorRangeSensor colorRangeSensor;
//
//    WebcamName webcam;
//    cameraNav camera;
//
//    Queue<Double> distanceMeasurements;
//    ElapsedTime distanceTimer = new ElapsedTime();
//
//    AnalogInput ultra;
//
//    @Override
//    public void init() {
//        // Init'
////        leftMotor = hardwareMap.get(DcMotorEx.class, "topSlideMotor");
////        rightMotor = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
////
////        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);
////        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);
////
////        //rightMotor.setDirection(DcMotor.Direction.REVERSE);
////        leftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
////        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
////        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////        leftMotor.getZeroPowerBehavior();
//
//        webcam = hardwareMap.get(WebcamName.class, "Webcam 1");
//        camera = new cameraNav(webcam, true);
//
//        // ultra = hardwareMap.analogInput.get("ultrasonic");
//        distance = hardwareMap.get(DistanceSensor.class, "distance");
//        distanceMeasurements = new LinkedList<>();
//
//        //colorSensor = hardwareMap.get(ColorSensor.class, "Color Sensor");
//        //colorRangeSensor = hardwareMap.get(ColorRangeSensor.class, "Color Sensor");
//
////        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);
////        wrist = new SimpleServo(hardwareMap, "wrist", 0, 355);
//////        outtakeClaw.setDirection(Servo.Direction.REVERSE);
////        intakeExtension.setInverted(true);
////        wrist.setInverted(true);
////        intakeExtension.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
//        //leftArm.setInverted(true);
//        //colorSensor.enableLed(false);
//    }
//
//    @Override
//    public void loop() {
//
//        double currentDistance = distance.getDistance(DistanceUnit.INCH);
//
//        // Add the current measurement to the queue
//        if (distanceTimer.milliseconds() > 50) {
//            distanceMeasurements.add(currentDistance);
//            distanceTimer.reset();
//        }
//
//        // Remove the oldest measurement if the queue exceeds the limit
//        if (distanceMeasurements.size() > 5) {
//            distanceMeasurements.poll();
//        }
//
//        // Calculate the average distance
//        double averageDistance = calculateAverage(distanceMeasurements);
//
//        // Display the distance and average on telemetry
//        //telemetry.addData("Current Distance (cm)", currentDistance);
//        //telemetry.addData("Average Distance (cm)", averageDistance);
//
//        //telemetry.addLine(String.format("Distance: %.2f", distance.getDistance(DistanceUnit.INCH)));
//
////        telemetry.addLine("Samples finish");
////        List<AprilTagDetection> detectedTags = camera.getftcPoseX();
////        telemetry.addLine("apriltag start");
////        for (AprilTagDetection aprilTag : detectedTags) {
////            String line = String.format("ID: %d | (x: %.2f, y: %.2f, z: %.2f)", aprilTag.id, aprilTag.ftcPose.x, aprilTag.ftcPose.y, aprilTag.ftcPose.z);
////            telemetry.addLine(line);
////        }
//
//        List<double[]> detectedSamples = camera.getRealWorldSampleLocations(averageDistance);
//        telemetry.addLine("samples start");
//        for (double[] coords : detectedSamples)
//            telemetry.addLine(String.format("x: %.2f, y: %.2f, z: %.2f", coords[0], coords[1], coords[2]));
//
//        telemetry.update();
//    }
//
//    private double calculateAverage(Queue<Double> measurements) {
//        double sum = 0;
//        for (double measurement : measurements) {
//            sum += measurement;
//        }
//        return measurements.isEmpty() ? 0 : sum / measurements.size();
//    }
//
//}