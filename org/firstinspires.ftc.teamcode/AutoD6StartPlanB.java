package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Autonomous(name = "AutoD6StartPlanB", group = "Competition")
public class AutoD6StartPlanB extends LinearOpMode {

    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;

    static final double MAT_INCHES = 24.0;
    static final double DRIVE_SPEED = 0.7;
    static final double TURN_SPEED = 0.38;
    static final double MIN_TURN_POWER = 0.22;
    static final double SCAN_ROTATE_SPEED = 0;

    static final double TURN_DIRECTION = 1.0;

    static final double SHOOTER_POWER = 0.55;
    static final double PUSHER_POWER = -1.0;
    static final double INTAKE_POWER = 1.0;

    static final int SHOOTER_SPINUP_MS = 1500;
    static final int FIRST_SHOOT_MS = 6000;
    static final int SECOND_SHOOT_MS = 4500;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor shooter;
    private DcMotor intake;

    private CRServo pusherServo;
    private IMU imu;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        frontLeft = hardwareMap.tryGet(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.tryGet(DcMotor.class, "frontRight");
        backLeft = hardwareMap.tryGet(DcMotor.class, "backLeft");
        backRight = hardwareMap.tryGet(DcMotor.class, "backRight");

        shooter = hardwareMap.tryGet(DcMotor.class, "shooter");
        intake = hardwareMap.tryGet(DcMotor.class, "intake");
        pusherServo = hardwareMap.tryGet(CRServo.class, "pusherServo");

        if (frontLeft != null) frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (backLeft != null) backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (shooter != null) shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);

        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            IMU.Parameters parameters = new IMU.Parameters(
                    new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.UP,
                            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                    )
            );
            imu.initialize(parameters);
        }

        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam1"),
                aprilTag
        );

        while (!isStarted() && !isStopRequested()) {
            List<AprilTagDetection> list = aprilTag.getDetections();
            telemetry.addData("Status", "Ready - AutoS2v3");
            telemetry.addData("Camera", visionPortal.getCameraState());
            telemetry.addData("Tags Visible", list.size());
            telemetry.update();
        }

        waitForStart();

        if (imu != null) {
            imu.resetYaw();
        }

        if (opModeIsActive()) {
            boolean foundTag = detectAndAimAtTag(2.0);

            if (foundTag) {
                telemetry.addData("Step 1", "Shooting first batch...");
                telemetry.update();
                shootBalls(FIRST_SHOOT_MS);
driveInches(-.25 * MAT_INCHES, DRIVE_SPEED, 6.0);
                telemetry.addData("Step 2", "Intaking...");
                telemetry.update();
                turnByDegrees(55);
                if (intake != null) intake.setPower(INTAKE_POWER);
                driveInches(2 * MAT_INCHES, DRIVE_SPEED, 6.0);
                driveInches(-0.1 * MAT_INCHES, DRIVE_SPEED, 6.0);
                turnByDegrees(-55);
                driveInches(-2.1 * MAT_INCHES, DRIVE_SPEED, 5.0);
                turnByDegrees(55);
                driveInches(-1.2 * MAT_INCHES, DRIVE_SPEED, 6.0);

            } else {
                telemetry.addData("Status", "No tag seen - running no-tag routine");
                telemetry.update();
                driveInches(-1.5 * MAT_INCHES, DRIVE_SPEED, 8.0);
                turnByDegrees(55);
                driveInches(2.0 * MAT_INCHES, DRIVE_SPEED, 6.0);
                turnByDegrees(-55);
                driveInches(-3.5 * MAT_INCHES, DRIVE_SPEED, 6.0);
                turnByDegrees(45);
                
            }

            telemetry.addData("Status", "AutoS2v3 Complete");
            telemetry.update();
        }

        stopAllActuators();
        visionPortal.close();
    }

    private boolean detectAndAimAtTag(double maxSearchSeconds) {
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);

        boolean sawTag = !aprilTag.getDetections().isEmpty();

        if (!sawTag) {
            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < maxSearchSeconds) {
                if (!aprilTag.getDetections().isEmpty()) {
                    sawTag = true;
                    break;
                }
                setDrivePower(
                        SCAN_ROTATE_SPEED,
                        -SCAN_ROTATE_SPEED,
                        SCAN_ROTATE_SPEED,
                        -SCAN_ROTATE_SPEED
                );
            }
            setDrivePower(0, 0, 0, 0);
        }

        if (sawTag) {
            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < 1.5) {
                List<AprilTagDetection> list = aprilTag.getDetections();
                if (list.isEmpty() || list.get(0).ftcPose == null) {
                    break;
                }

                double yaw = list.get(0).ftcPose.yaw;
                if (Math.abs(yaw) < 2.5) {
                    break;
                }

                double mag = Range.clip(Math.abs(yaw) * 0.025, 0.16, 0.25);
                double turnPower = Math.copySign(mag, yaw);

                setDrivePower(turnPower, -turnPower, turnPower, -turnPower);
            }
            setDrivePower(0, 0, 0, 0);
        }

        return sawTag;
    }

    private void shootBalls(int durationMs) {
        if (!opModeIsActive()) return;

        if (shooter != null) shooter.setPower(SHOOTER_POWER);
        sleep(SHOOTER_SPINUP_MS);

        if (pusherServo != null) pusherServo.setPower(PUSHER_POWER);
        sleep(durationMs);

        if (pusherServo != null) pusherServo.setPower(0.0);
        if (shooter != null) shooter.setPower(0.0);
    }

    private void driveInches(double inches, double speed, double timeoutSeconds) {
        if (frontLeft == null || frontRight == null || backLeft == null || backRight == null) {
            return;
        }

        int targetTicks = (int) Math.round(
                (inches / (WHEEL_DIAMETER_INCHES * Math.PI)) * TICKS_PER_REV
        );

        setMotorMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setTargetPosition(targetTicks);
        frontRight.setTargetPosition(targetTicks);
        backLeft.setTargetPosition(targetTicks);
        backRight.setTargetPosition(targetTicks);

        setMotorMode(DcMotor.RunMode.RUN_TO_POSITION);

        double absSpeed = Math.abs(speed);
        setDrivePower(absSpeed, absSpeed, absSpeed, absSpeed);

        runtime.reset();
        while (opModeIsActive()
                && runtime.seconds() < timeoutSeconds
                && (frontLeft.isBusy()
                || frontRight.isBusy()
                || backLeft.isBusy()
                || backRight.isBusy())) {

            telemetry.addData("Driving", "%d / %d ticks", frontLeft.getCurrentPosition(), targetTicks);
            telemetry.update();
        }

        setDrivePower(0, 0, 0, 0);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void turnByDegrees(double degreesToTurn) {
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double target = Math.abs(degreesToTurn);
        if (target < 0.5) return;

        double direction = Math.signum(degreesToTurn);
        double totalRotated = 0.0;
        double lastHeading = getHeading();

        runtime.reset();
        while (opModeIsActive() && totalRotated < target && runtime.seconds() < 3.0) {
            double currentHeading = getHeading();
            totalRotated += Math.abs(wrapAngle(currentHeading - lastHeading));
            lastHeading = currentHeading;

            double remaining = target - totalRotated;
            double mag = Range.clip(remaining * 0.015, MIN_TURN_POWER, TURN_SPEED);
            double power = mag * direction;

            setDrivePower(power, -power, power, -power);

            telemetry.addData("Turning", "%.0f / %.0f deg", totalRotated, target);
            telemetry.update();
        }

        setDrivePower(0, 0, 0, 0);
    }

    private void stopAllActuators() {
        setDrivePower(0, 0, 0, 0);
        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
        if (pusherServo != null) pusherServo.setPower(0);
    }

    private void setMotorMode(DcMotor.RunMode mode) {
        if (frontLeft != null) frontLeft.setMode(mode);
        if (frontRight != null) frontRight.setMode(mode);
        if (backLeft != null) backLeft.setMode(mode);
        if (backRight != null) backRight.setMode(mode);
    }

    private void setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (frontLeft != null) frontLeft.setZeroPowerBehavior(behavior);
        if (frontRight != null) frontRight.setZeroPowerBehavior(behavior);
        if (backLeft != null) backLeft.setZeroPowerBehavior(behavior);
        if (backRight != null) backRight.setZeroPowerBehavior(behavior);
    }

    private double getHeading() {
        if (imu == null) return 0.0;
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private double wrapAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private void setDrivePower(double fl, double fr, double bl, double br) {
        if (frontLeft != null) frontLeft.setPower(fl);
        if (frontRight != null) frontRight.setPower(fr);
        if (backLeft != null) backLeft.setPower(bl);
        if (backRight != null) backRight.setPower(br);
    }
}
