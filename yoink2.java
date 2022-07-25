package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.JustLoggingAccelerationIntegrator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvInternalCamera;
import org.openftc.easyopencv.OpenCvPipeline;


@Autonomous(name = "yoink2")
public class yoink2 extends LinearOpMode {
    OpenCvInternalCamera phoneCam;
    FreightFrenzy pipeline;

    @Override
    public void runOpMode() {
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        phoneCam = OpenCvCameraFactory.getInstance().createInternalCamera(OpenCvInternalCamera.CameraDirection.BACK, cameraMonitorViewId);
        pipeline = new FreightFrenzy();

        phoneCam.setPipeline(pipeline);

        phoneCam.setViewportRenderingPolicy(OpenCvCamera.ViewportRenderingPolicy.OPTIMIZE_VIEW);

        phoneCam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                phoneCam.startStreaming(320, 240, OpenCvCameraRotation.SIDEWAYS_RIGHT);
            }

            @Override
            public void onError(int errorCode) {

            }
        });
        /*-----------------------------------------------------------------------------------------*/
        waitForStart();
        if (opModeIsActive()){
            sleep(1000);
            telemetry.addData("cap location", pipeline.location);
            telemetry.addData("left%", pipeline.bruh());
            telemetry.addData("left%", pipeline.why());
            telemetry.update();
            sleep(29000);
        }
    }

    public static class FreightFrenzy extends OpenCvPipeline{
        Mat mat = new Mat();
        double leftValue;
        double middleValue;

        public enum Location{
            Left,
            Middle,
            Right,
            None
        }

        private Location location;

        static final Rect Left_ROI = new Rect(
            new Point(10,175),
            new Point(55,210));

        static final Rect Middle_ROI = new Rect(
            new Point (200,175),
            new Point (250,210));

        static double Percent_Color_threshold = 0.6;

        @Override
        public Mat processFrame(Mat input){
            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGB2HSV);
            Scalar lowHLS = new Scalar(0, 23, 56);
            Scalar highHLS = new Scalar(180, 35, 90);
            //0, 23, 56
            //180, 35, 90

            Core.inRange(mat, lowHLS, highHLS, mat);
            Mat left = mat.submat(Left_ROI);
            Mat middle = mat.submat(Middle_ROI);

            leftValue = Core.sumElems(left).val[0] / Left_ROI.area()/255;
            middleValue = Core.sumElems(middle).val[0] / Middle_ROI.area()/255;

            boolean capLeft = leftValue > Percent_Color_threshold;
            boolean capMiddle = middleValue > Percent_Color_threshold;

            if (capLeft && capMiddle){
                if (leftValue > middleValue){
                    location = Location.Left;
                }else {
                    location = Location.Right;
                }
            }else if(capLeft){
                location = Location.Left;
            }else if(capMiddle){
                location = Location.Middle;
            }else{
                location = Location.None;
            }

            return mat;
        }
        public double bruh(){
            return Math.round(leftValue*100);
        }
        public double why(){
            return Math.round(middleValue*100);
        }
    }
}