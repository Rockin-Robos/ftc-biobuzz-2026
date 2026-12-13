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

@Autonomous(name = "FullAutoRmiddleTopBetter", group = "Competition")
public class FullAutoRmiddleTopBetter extends LinearOpMode {
    // ================ TUNING SETTINGS ================
    static final double TICKS_PER_REV = 537.7;          // 537.7 for goBILDA 312 RPM | 1120 for REV HD Hex 40:1
    static final double WHEEL_DIAMETER_INCHES = 3.78;   // 3.78" (96mm) Mecanum | 4.0" (100mm) Mecanum

    static final double MAT_INCHES = 24.0;              // 1 FTC mat = 24 inches
    static final double DRIVE_SPEED = 0.85;             // Faster drive so we don't run out of the 30s Auto timer
    static final double TURN_SPEED = 0.38;              // Faster IMU turn speed
    static final double MIN_TURN_POWER = 0.22;          // Prevents stalling on mats near the end of a turn
    static final double SCAN_ROTATE_SPEED = 0.18;       // Slow scan speed if tag isn't immediately centered

    // Change 1.0 to -1.0 below if the 69-degree turn turns the wrong direction toward the field balls!
    static final double TURN_75_DIRECTION = 1.0;
    static final double FINAL_TURN_DEGREES = 180.0;     // <-- CHANGE THIS NUMBER to manually adjust the final turn
    static final double SHOOTER_POWER = 0.52;           // Shooter speed
    static final double PUSHER_POWER = -1.0;            // Pusher servo speed
    static final double INTAKE_POWER = 1.0;             // Full intake power

    static final int SHOOTER_SPINUP_MS = 2000;          // 2.0s initial spin-up before feeding
    static final int FIRST_SHOOT_MS = 7500;             // 7.5s shooting pre-loaded balls
    static final int SECOND_SHOOT_MS = 6000;            // 6.0s shooting collected balls
    // =================================================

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

        frontLeft   = hardwareMap.tryGet(DcMotor.class, "frontLeft");
        frontRight  = hardwareMap.tryGet(DcMotor.class, "frontRight");
        backLeft    = hardwareMap.tryGet(DcMotor.class, "backLeft");
        backRight   = hardwareMap.tryGet(DcMotor.class, "backRight");
        shooter     = hardwareMap.tryGet(DcMotor.class, "shooter");
        intake      = hardwareMap.tryGet(DcMotor.class, "intake");
        pusherServo = hardwareMap.tryGet(CRServo.class, "pusherServo");

        if (frontLeft != null) frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (backLeft != null) backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (shooter != null) shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
            imu.initialize(parameters);
        }

        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam1"), aprilTag);

        while (!isStarted() && !isStopRequested()) {
            List<AprilTagDetection> list = aprilTag.getDetections();
            telemetry.addData("Status", "Ready - FullAutoRmiddleBottom");
            telemetry.addData("Camera", visionPortal.getCameraState());
            telemetry.addData("Tags Visible", list.size());
            telemetry.update();
        }

        waitForStart();
        if (imu != null) imu.resetYaw();

        if (opModeIsActive()) {

            // =====================================
            // STEP 1: STAY STILL, DETECT TAG & SHOOT
            // =====================================
            telemetry.addData("Step 1", "Detecting AprilTag in front of hive...");
            telemetry.update();

            detectAndAimAtTag(2.0);
            shootBalls(FIRST_SHOOT_MS);

            // =====================================
            // STEP 2: TURN 180 DEGREES & GO FORWARD 1 MAT
            // =====================================
            telemetry.addData("Step 2", "Turning 180 degrees...");
            telemetry.update();
            turnByDegrees(60);
            sleep(100);

            telemetry.addData("Step 2", "Driving forward 1 mat (24 in)...");
            telemetry.update();
            driveInches(1.4* MAT_INCHES, DRIVE_SPEED);
            sleep(100);
            
            telemetry.addData("Step 2", "Intake ON - driving 5 mats (120 in)...");
            telemetry.update();
            if (intake != null) intake.setPower(INTAKE_POWER);
            driveInches(5.0 * MAT_INCHES, DRIVE_SPEED);
            sleep(1500);

            // =====================================
            // STEP 3: TURN 69 DEGREES, INTAKE ON, DRIVE 5 MATS
            // =====================================
            telemetry.addData("Step 3", "Turning 69 degrees...");
            telemetry.update();
            turnByDegrees(0 * TURN_75_DIRECTION);
            turnByDegrees(45*TURN_75_DIRECTION);
            sleep(100);

            telemetry.addData("Step 3", "Intake ON - driving 5 mats (120 in)...");
            telemetry.update();
            if (intake != null) intake.setPower(INTAKE_POWER);
            driveInches(5.0 * MAT_INCHES, DRIVE_SPEED);
            sleep(1500);

            // =====================================
            // STEP 4: COME BACK 2 MATS, TURN 69 DEGREES, GO BACK 1 MAT
            // =====================================
            telemetry.addData("Step 4", "Returning 2 mats back...");
            telemetry.update();
            driveInches(-2.0 * MAT_INCHES, DRIVE_SPEED);
            sleep(100);

            // Turn intake off once back at the shooting zone
            if (intake != null) intake.setPower(0.0);

            telemetry.addData("Step 4", "Turning 69 degrees back...");
            telemetry.update();
            turnByDegrees(-20.0 * TURN_75_DIRECTION);
            sleep(100);

            telemetry.addData("Step 4", "Driving 1 mat back to hive spot...");
            telemetry.update();
            driveInches(-2.0 * MAT_INCHES, DRIVE_SPEED);
            sleep(100);
            
            // =============================================
            // STEP 5: Use If statements to detect April Tags
            // =============================================
            if(aprilTag == null) {
                // Code if we can't see the April tag
                telemetry.addData("Status", "Didn't detect April Tag");
                turnByDegrees(90*TURN_75_DIRECTION);
                driveInches(2*MAT_INCHES, DRIVE_SPEED);
                turnByDegrees(45*-TURN_75_DIRECTION);
                driveInches(5*MAT_INCHES , DRIVE_SPEED);
                turnByDegrees(90*TURN_75_DIRECTION);
            }
            else{
                telemetry.addData("Status", "Did detect April Tag");
                shootBalls(SECOND_SHOOT_MS);
            }
            telemetry.addData("Status", "FullAutoRmiddleTop Complete!");
            telemetry.update();
            
            
        }

        visionPortal.close();
    }

    // Looks for AprilTag (slowly scanning if not immediately visible) and centers on it
    private boolean detectAndAimAtTag(double maxSearchSeconds) {
        boolean sawTag = !aprilTag.getDetections().isEmpty();

        if (!sawTag) {
            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < maxSearchSeconds) {
                if (!aprilTag.getDetections().isEmpty()) {
                    sawTag = true;
                    break;
                }
                setDrivePower(SCAN_ROTATE_SPEED, -SCAN_ROTATE_SPEED, SCAN_ROTATE_SPEED, -SCAN_ROTATE_SPEED);
            }
            setDrivePower(0, 0, 0, 0);
        }

        if (sawTag) {
            runtime.reset();
            while (opModeIsActive() && runtime.seconds() < 1.5) {
                List<AprilTagDetection> list = aprilTag.getDetections();
                if (!list.isEmpty() && list.get(0).ftcPose != null) {
                    double yaw = list.get(0).ftcPose.yaw;
                    if (Math.abs(yaw) < 2.5) break;

                    double turnPower = Range.clip(yaw * 0.025, -0.25, 0.25);
                    if (Math.abs(turnPower) < 0.16) {
                        turnPower = Math.signum(turnPower) * 0.16;
                    }
                    setDrivePower(turnPower, -turnPower, turnPower, -turnPower);
                } else {
                    break;
                }
            }
            setDrivePower(0, 0, 0, 0);
        }

        return sawTag;
    }

    // Spins up shooter and feeds with pusher servo for durationMs
    private void shootBalls(int durationMs) {
        if (!opModeIsActive()) return;

        if (shooter != null) shooter.setPower(SHOOTER_POWER);
        sleep(SHOOTER_SPINUP_MS);

        if (pusherServo != null) pusherServo.setPower(PUSHER_POWER);
        sleep(durationMs);

        if (pusherServo != null) pusherServo.setPower(0.0);
        if (shooter != null) shooter.setPower(0.0);
    }

    // Drives forward (+ inches) or backward (- inches) using motor encoders
    private void driveInches(double inches, double speed) {
        if (frontLeft == null || frontRight == null || backLeft == null || backRight == null) return;

        int targetTicks = (int) ((inches / (WHEEL_DIAMETER_INCHES * Math.PI)) * TICKS_PER_REV);

        setMotorMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setTargetPosition(targetTicks);
        frontRight.setTargetPosition(targetTicks);
        backLeft.setTargetPosition(targetTicks);
        backRight.setTargetPosition(targetTicks);

        setMotorMode(DcMotor.RunMode.RUN_TO_POSITION);
        setDrivePower(speed, speed, speed, speed);

        runtime.reset();
        while (opModeIsActive()
                && runtime.seconds() < 4.5
                && frontLeft.isBusy() && frontRight.isBusy()
                && backLeft.isBusy() && backRight.isBusy()) {
            telemetry.addData("Driving", "%d / %d ticks", frontLeft.getCurrentPosition(), targetTicks);
            telemetry.update();
        }

        setDrivePower(0, 0, 0, 0);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // Turns by a relative angle (e.g., 180.0, 69.0, -69.0) using the IMU
    private void turnByDegrees(double degreesToTurn) {
        double totalRotated = 0.0;
        double lastHeading = getHeading();
        double direction = Math.signum(degreesToTurn);
        double target = Math.abs(degreesToTurn);

        runtime.reset();
        while (opModeIsActive() && totalRotated < target && runtime.seconds() < 2.5) {
            double currentHeading = getHeading();
            totalRotated += Math.abs(wrapAngle(currentHeading - lastHeading));
            lastHeading = currentHeading;

            double remaining = target - totalRotated;
            double power = Range.clip(remaining * 0.015, MIN_TURN_POWER, TURN_SPEED) * direction;
            setDrivePower(power, -power, power, -power);
            telemetry.addData("Turning", "%.0f / %.0f deg", totalRotated, target);
            telemetry.update();
        }
        setDrivePower(0, 0, 0, 0);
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