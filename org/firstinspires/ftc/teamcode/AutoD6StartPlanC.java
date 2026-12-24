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

@Autonomous(name = "AutoD6StartPlanC", group = "Competition")
public class AutoD6StartPlanC extends LinearOpMode {

    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;
    static final double STRAFE_CORRECTION = 1.1;

    static final double DRIVE_SPEED = 0.7;
    static final double STRAFE_SPEED = 0.6;
    static final double COLLECT_SPEED = 0.4;
    static final double TURN_SPEED = 0.38;
    static final double MIN_TURN_POWER = 0.22;

    // ---- Path distances (inches) - tune these on the field ----
    static final double BACK_OFF_INCHES = 6.0;
    static final double STRAFE_TO_WALL_INCHES = 48.0;
    static final double COLLECT_FORWARD_INCHES = 24.0;
    static final double STRAFE_LEFT_INCHES = 12.0;
    static final double FINAL_BACKUP_INCHES = 96.0;

    // Goal AprilTag IDs (check with the Init telemetry)
    static final int[] GOAL_TAG_IDS = {20, 24};

    static final double SHOOTER_POWER = 0.55;
    static final double PUSHER_POWER = -1.0;
    static final double INTAKE_POWER = 1.0;

    static final int SHOOTER_SPINUP_MS = 1500;
    static final int FIRST_SHOOT_MS = 6000;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor shooter;
    private DcMotor intake;
    private CRServo pusherServo;
    private IMU imu;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private final ElapsedTime runtime = new ElapsedTime();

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
            telemetry.addData("Status", "Ready - AutoD6StartPlanC");
            telemetry.addData("Camera", visionPortal.getCameraState());
            telemetry.addData("Tags Visible", list.size());
            for (AprilTagDetection d : list) {
                if (d.ftcPose != null) {
                    telemetry.addData("Tag " + tagId(d), "bearing %.1f  yaw %.1f  range %.1f",
                            d.ftcPose.bearing, d.ftcPose.yaw, d.ftcPose.range);
                } else {
                    telemetry.addData("Tag " + tagId(d), "no pose");
                }
            }
            if (!list.isEmpty() && tagId(list.get(0)) == -1) {
                telemetry.addData("Tag ID not found. Fields", detectionFieldNames(list.get(0)));
            }
            telemetry.addData("IMU", imu != null ? "OK" : "MISSING");
            telemetry.update();
        }

        if (isStopRequested()) {
            visionPortal.close();
            return;
        }

        if (imu != null) imu.resetYaw();

        boolean foundTag = detectAndAimAtTag(2.0);

        if (foundTag) {
            telemetry.addData("Step", "Shooting");
            telemetry.update();
            shootBalls(FIRST_SHOOT_MS);
        } else {
            telemetry.addData("Step", "No goal tag - skipping shot");
            telemetry.update();
        }

        turnToHeading(0);

        driveInches(-BACK_OFF_INCHES, DRIVE_SPEED, 2.0);

        strafeInches(STRAFE_TO_WALL_INCHES, STRAFE_SPEED, 3.0);

        if (intake != null) intake.setPower(INTAKE_POWER);
        driveInches(COLLECT_FORWARD_INCHES, COLLECT_SPEED, 4.0);

        strafeInches(-STRAFE_LEFT_INCHES, STRAFE_SPEED, 2.0);

        turnToHeading(0);

        driveInches(-FINAL_BACKUP_INCHES, DRIVE_SPEED, 6.0);

        telemetry.addData("Status", "AutoD6StartPlanC Complete");
        telemetry.update();

        stopAllActuators();
        visionPortal.close();
    }

    private int tagId(AprilTagDetection d) {
        try {
            return d.getClass().getField("id").getInt(d);
        } catch (Exception ignored) { }
        try {
            return ((Number) d.getClass().getMethod("getId").invoke(d)).intValue();
        } catch (Exception ignored) { }
        try {
            Object md = d.getClass().getField("metadata").get(d);
            if (md != null) return md.getClass().getField("id").getInt(md);
        } catch (Exception ignored) { }
        return -1;
    }

    private String detectionFieldNames(AprilTagDetection d) {
        StringBuilder sb = new StringBuilder();
        for (java.lang.reflect.Field f : d.getClass().getFields()) {
            sb.append(f.getName()).append(' ');
        }
        for (java.lang.reflect.Method m : d.getClass().getMethods()) {
            if (m.getParameterTypes().length == 0 && m.getDeclaringClass() != Object.class) {
                sb.append(m.getName()).append("() ");
            }
        }
        return sb.toString();
    }

    private AprilTagDetection findGoalTag() {
        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (d.ftcPose == null) continue;
            for (int id : GOAL_TAG_IDS) {
                if (tagId(d) == id) return d;
            }
        }
        return null;
    }

    private boolean detectAndAimAtTag(double maxSearchSeconds) {
        runtime.reset();
        AprilTagDetection tag = findGoalTag();
        while (tag == null && opModeIsActive() && runtime.seconds() < maxSearchSeconds) {
            sleep(20);
            tag = findGoalTag();
        }
        if (tag == null) return false;

        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
        runtime.reset();
        while (opModeIsActive() && runtime.seconds() < 1.5) {
            tag = findGoalTag();
            if (tag == null) break;

            double bearing = tag.ftcPose.bearing;
            if (Math.abs(bearing) < 2.0) break;

            double mag = Range.clip(Math.abs(bearing) * 0.02, 0.16, 0.25);
            double power = -Math.copySign(mag, bearing);
            setDrivePower(power, -power, power, -power);

            telemetry.addData("Aiming", "tag %d  bearing %.1f", tagId(tag), bearing);
            telemetry.update();
        }
        setDrivePower(0, 0, 0, 0);
        return true;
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

    private int inchesToTicks(double inches) {
        return (int) Math.round((inches / (WHEEL_DIAMETER_INCHES * Math.PI)) * TICKS_PER_REV);
    }

    private void driveInches(double inches, double speed, double timeoutSeconds) {
        int t = inchesToTicks(inches);
        runToPosition(t, t, t, t, speed, timeoutSeconds, "Driving");
    }

    // Positive = strafe right, negative = strafe left (mecanum)
    private void strafeInches(double inches, double speed, double timeoutSeconds) {
        int t = inchesToTicks(inches * STRAFE_CORRECTION);
        runToPosition(t, -t, -t, t, speed, timeoutSeconds, "Strafing");
    }

    private void runToPosition(int fl, int fr, int bl, int br,
                               double speed, double timeoutSeconds, String label) {
        if (frontLeft == null || frontRight == null || backLeft == null || backRight == null) {
            return;
        }
        if (!opModeIsActive()) return;

        setMotorMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setTargetPosition(fl);
        frontRight.setTargetPosition(fr);
        backLeft.setTargetPosition(bl);
        backRight.setTargetPosition(br);

        setMotorMode(DcMotor.RunMode.RUN_TO_POSITION);

        double p = Math.abs(speed);
        setDrivePower(p, p, p, p);

        runtime.reset();
        while (opModeIsActive()
                && runtime.seconds() < timeoutSeconds
                && (frontLeft.isBusy() || frontRight.isBusy()
                || backLeft.isBusy() || backRight.isBusy())) {
            telemetry.addData(label, "%d / %d ticks", frontLeft.getCurrentPosition(), fl);
            telemetry.update();
        }

        setDrivePower(0, 0, 0, 0);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // Turns to an absolute IMU heading (0 = the way the robot faced at Start)
    private void turnToHeading(double targetDeg) {
        if (imu == null || !opModeIsActive()) return;
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);

        runtime.reset();
        while (opModeIsActive() && runtime.seconds() < 2.0) {
            double error = wrapAngle(targetDeg - getHeading());
            if (Math.abs(error) < 2.0) break;

            double mag = Range.clip(Math.abs(error) * 0.015, MIN_TURN_POWER, TURN_SPEED);
            double power = -Math.copySign(mag, error);
            setDrivePower(power, -power, power, -power);

            telemetry.addData("Squaring up", "error %.1f deg", error);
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