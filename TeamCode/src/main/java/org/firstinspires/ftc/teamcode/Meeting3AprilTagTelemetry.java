package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "M3 AprilTag Telemetry", group = "Lessons")
// Meeting 3 is finished. Delete the @Disabled line below to show this program on the Driver Station again.
@Disabled
public class Meeting3AprilTagTelemetry extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        // SETUP: the configured webcam name must match exactly.
        AprilTagProcessor tags = AprilTagProcessor.easyCreateWithDefaults();
        VisionPortal camera = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"), tags);
        DcMotor rightMotor = hardwareMap.get(DcMotor.class, "rightDrive");
        rightMotor.setPower(0.0);
        DcMotor leftMotor = hardwareMap.get(DcMotor.class, "leftDrive");
        leftMotor.setPower(0);

        // The finally block releases the camera even if we Stop during INIT.
        try {
            telemetry.addLine("Camera opening. Press Start when ready.");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                List<AprilTagDetection> detections = tags.getDetections();
                telemetry.addData("Camera", camera.getCameraState());
                telemetry.addData("Detections", detections.size());
                if (detections.isEmpty()) {
                    telemetry.addLine("No tags visible yet.");
                    rightMotor.setPower(0);
                    leftMotor.setPower(0);
                }

                // READ: single tags and clusters share the same pose fields.
                for (AprilTagDetection detection : detections) {
                    if (detection.ftcPose != null) {
                        if (detection.ftcPose.range > 32 && detection.ftcPose.range < 64) {
                            rightMotor.setPower(2.5);
                            leftMotor.setPower(-2.5);
                        } else {
                            rightMotor.setPower(0);
                            leftMotor.setPower(0);
                        }

                        // SHOW: default units are inches and degrees.
                        telemetry.addLine("--- Target pose ---");
                        // Range: camera-to-target distance in the X-Y plane (centimetera).
                        // It ignores height (Z): sqrt(X*X + Y*Y).
                        telemetry.addData("Range (In)", "%.1f", detection.ftcPose.range);
                        // Bearing: left/right angle (degrees); left +, right -, centered 0.
                        telemetry.addData("Bearing (deg)", "%.1f", detection.ftcPose.bearing);
                        // Elevation: up/down angle (degrees); above +, below -, level 0.
                        telemetry.addData("Elevation (deg)", "%.1f", detection.ftcPose.elevation);
                        telemetry.addData("X / Y / Z (Cm)", "%.1f / %.1f / %.1f",
                                detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z);
                    } else {
                        telemetry.addLine("Tag seen; no distance. Check tag library/size.");
                    }

                    /*
                    if (detection.ftcPose.range < 32) {
                        rightMotor.setPower(5);
                        leftMotor.setPower(-5);
                    } else if (detection.ftcPose == null) {
                        rightMotor.setPower(0);
                        leftMotor.setPower(0);
                    } else {
                        rightMotor.setPower(0);
                        leftMotor.setPower(0);
                    }
                    */
                }
                telemetry.update();
                sleep(50);
            }
        } finally {
            camera.close();
        }
    }
}
