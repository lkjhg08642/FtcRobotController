package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

public class Power_Play extends OpenCvPipeline{
    Telemetry telemetry;

    public Power_Play(Telemetry telemetry) {
        this.telemetry = telemetry;
    }
    Mat mat = new Mat();
    double ROIVal;

    public enum Location{
        Red,
        Green,
        Blue
    }

    private Location location;

    static final Rect ROI = new Rect(
        //new Point(45,30),
        //new Point(120,200));

        new Point(140,160),
        new Point(160,200));

        //new Point(200,35),
        //new Point(300,200));
    @Override
    public Mat processFrame(Mat input){        
        Scalar lowRed = new Scalar(0, 0, 170);
        Scalar highRed = new Scalar(30, 40, 190);

        Scalar lowGreen = new Scalar(80, 120, 40);
        Scalar highGreen = new Scalar(255, 130, 75);

        Scalar lowBlue = new Scalar(120, 45, 10);
        Scalar highBlue = new Scalar(150, 75, 20);
        
        Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
        Core.inRange(mat, lowGreen, highGreen, mat);
        Mat subMat = mat.submat(ROI);
        ROIVal = Core.sumElems(subMat).val[0] / ROI.area()/255;
        // telemetry.addData("val", ROIVal);
        // telemetry.update();
        // return mat;
        if(ROIVal > 0.2){
            location = Location.Green;
            telemetry.addData("roi value green", ROIVal);
            telemetry.addData("location enum", location);
            telemetry.update();
            return mat;
        }else{
            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
            Core.inRange(mat, lowRed, highRed, mat);
            Mat subMat1 = mat.submat(ROI);
            ROIVal = Core.sumElems(subMat1).val[0] / ROI.area()/255;
            if(ROIVal > 0.4){
                location = Location.Red;
                telemetry.addData("roi value red", ROIVal);
                telemetry.addData("location enum", location);
                telemetry.update();
                return mat;
            }else{
                Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2BGR);
                Core.inRange(mat, lowBlue, highBlue, mat);
                Mat subMat2 = mat.submat(ROI);
                ROIVal = Core.sumElems(subMat2).val[0] / ROI.area()/255;
                location = Location.Blue;
                telemetry.addData("roi value blue", ROIVal);
                telemetry.addData("location enum", location);
                telemetry.update();
                return mat;
            }
        }
    }
    public double bruh(){
        return Math.round(ROIVal*100);
    }
}
