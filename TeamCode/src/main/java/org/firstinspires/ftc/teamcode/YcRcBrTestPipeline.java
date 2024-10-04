package org.firstinspires.ftc.teamcode;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.opencv.core.RotatedRect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.util.ArrayList;

public class YcRcBrTestPipeline extends OpenCvPipeline
{
    Mat filterMat = new Mat();
    Mat cbMat = new Mat();
    Mat blueFilerMat = new Mat();
    Mat blueFilteredMat = new Mat();

    Mat erodeElement = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(3.5, 3.5));
    Mat dilateElement = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(3.5, 3.5));

    static final int BLUE_MASK_THRESHOLD = 150;
    static final Scalar BLUE = new Scalar(0, 0, 255);

    @Override
    public Mat processFrame(Mat input) {

        Imgproc.cvtColor(input, filterMat, Imgproc.COLOR_RGB2YCrCb);

        Core.extractChannel(filterMat, cbMat, 2);

        Imgproc.threshold(cbMat, blueFilerMat, BLUE_MASK_THRESHOLD, 255, Imgproc.THRESH_BINARY);

        morphMask(blueFilerMat, blueFilteredMat);

        ArrayList<MatOfPoint> blueContoursList = new ArrayList<>();
        Imgproc.findContours(blueFilteredMat, blueContoursList, new Mat(), Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_NONE);

        for(MatOfPoint contour : blueContoursList)
        {
            analyzeContour(contour, input, "Blue");
        }



        return blueFilteredMat;
    }

    void morphMask(Mat input, Mat output)
    {
        /*
         * Apply erosion and dilation for noise reduction
         */
        Imgproc.erode(input, output, erodeElement);
        Imgproc.erode(output, output, erodeElement);

        Imgproc.dilate(output, output, dilateElement);
        Imgproc.dilate(output, output, dilateElement);
    }
}