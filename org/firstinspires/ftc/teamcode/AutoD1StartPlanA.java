package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Autonomous(name = "AutoD1StartPlanA", group = "Competition")
public class AutoD1StartPlanA extends LinearOpMode {

    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;
    static final double STRAFE_CORRECTION = 1.1;

    // ---- Tag check ----
    static final int FIRST_LOOK_MS = 1000;      // how long to look for a tag right after Start
    static final int WAIT_IF_NO_TAG_MS = 15000; // wait this long if no tag was seen
    static final int SECOND_LOOK_MS = 1000;     // how long to look again after the wait
    // true = still back up and strafe (no shooting) if the tag is never seen
    static final boolean MOVE_EVEN_WITHOUT_TAG = true;

    // ---- Shooter ----
    // D1 is a different distance from the goal than D6: tune this on the field.
    static final double SHOOTER_VELOCITY = 1250;        // ticks per second
    static final double SHOOTER_READY_TOLERANCE = 50;
    static final int SHOOTER_STEADY_MS = 300;
    static final int SHOOTER_SPINUP_MAX_MS = 2000;
    static final int PRE_SPIN_MS = 2000;                // start spinning this long before the second look
    static final double PUSHER_POWER = -1.0;
    static final double FEED_INTAKE_POWER = 0.4;
    static final int SHOOT_MS = 6000;

    // ---- Moves ----
    static final double BACKUP_INCHES = 18.0;
    static final double STRAFE_LEFT_INCHES = 48.0;
    static final double DRIVE_SPEED = 0.7;
    static final double STRAFE_SPEED = 0.6;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx shooter;
    private DcMotor intake;
    private CRServo pusherServo;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        frontLeft = hardwareMap.tryGet(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.tryGet(DcMotor.class, "frontRight");
        backLeft = hardwareMap.tryGet(DcMotor.class, "backLeft");
        backRight = hardwareMap.tryGet(DcMotor.class, "backRight");

        shooter = hardwareMap.tryGet(DcMotorEx.class, "shooter");
        intake = hardwareMap.tryGet(DcMotor.class, "intake");
        pusherServo = hardwareMap.tryGet(CRServo.class, "pusherServo");

        if (frontLeft != null) frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (backLeft != null) backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (shooter != null) {
            shooter.setDirection(DcMotorSimple.Direction.FORWARD);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);

        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam1"),
                aprilTag
        );

        while (!isStarted() && !isStopRequested()) {
            List<AprilTagDetection> list = aprilTag.getDetections();
            telemetry.addData("Status", "Ready - AutoD1TagShoot");
            telemetry.addData("Camera", visionPortal.getCameraState());
            telemetry.addData("Tags Visible", list.size());
            for (AprilTagDetection d : list) {
                if (d.ftcPose != null) {
                    telemetry.addData("Tag", "bearing %.1f  range %.1f", d.ftcPose.bearing, d.ftcPose.range);
                }
            }
            telemetry.update();
        }
        if (isStopRequested()) {
            visionPortal.close();
            return;
        }

        // 1. Look for a tag right away
        step("Looking for tag");
        boolean sawTag = lookForTag(FIRST_LOOK_MS);

        // 2. No tag: wait 15 s, then look again
        if (!sawTag) {
            ElapsedTime wait = new ElapsedTime();
            boolean spinning = false;
            while (opModeIsActive() && wait.milliseconds() < WAIT_IF_NO_TAG_MS) {
                double left = (WAIT_IF_NO_TAG_MS - wait.milliseconds()) / 1000.0;
                if (!spinning && left * 1000 <= PRE_SPIN_MS && shooter != null) {
                    shooter.setVelocity(SHOOTER_VELOCITY);
                    spinning = true;
                }
                telemetry.addData("Step", "No tag - waiting %.1f s", left);
                telemetry.update();
                sleep(50);
            }
            step("Looking for tag again");
            sawTag = lookForTag(SECOND_LOOK_MS);
        }

        // 3. Tag seen: shoot
        if (sawTag) {
            step("Tag seen - shooting");
            spinUpShooter();
            if (pusherServo != null) pusherServo.setPower(PUSHER_POWER);
            if (intake != null) intake.setPower(FEED_INTAKE_POWER);
            sleep(SHOOT_MS);
            stopShooting();
        } else {
            stopShooting();
            step("No tag - not shooting");
        }

        // 4. Back 18", strafe left 48"
        if (sawTag || MOVE_EVEN_WITHOUT_TAG) {
            step("Back 18 in");
            driveInches(-BACKUP_INCHES, DRIVE_SPEED, 2.5);
            step("Strafe left 48 in");
            strafeInches(-STRAFE_LEFT_INCHES, STRAFE_SPEED, 4.0);
        }

        step("AutoD1TagShoot Complete");
        stopAll();
        visionPortal.close();
    }

    // Returns true if any AprilTag is seen within maxMs.
    private boolean lookForTag(int maxMs) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < maxMs) {
            if (!aprilTag.getDetections().isEmpty()) return true;
            sleep(20);
        }
        return !aprilTag.getDetections().isEmpty();
    }

    private void step(String name) {
        telemetry.addData("Step", name);
        telemetry.update();
    }

    private void spinUpShooter() {
        if (shooter == null || !opModeIsActive()) return;
        shooter.setVelocity(SHOOTER_VELOCITY);
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime inRange = new ElapsedTime();
        boolean wasInRange = false;
        while (opModeIsActive() && timer.milliseconds() < SHOOTER_SPINUP_MAX_MS) {
            double v = shooter.getVelocity();
            boolean ok = Math.abs(v - SHOOTER_VELOCITY) < SHOOTER_READY_TOLERANCE;
            if (ok && !wasInRange) inRange.reset();
            wasInRange = ok;
            telemetry.addData("Shooter", "%.0f / %.0f ticks/s", v, SHOOTER_VELOCITY);
            telemetry.update();
            if (ok && inRange.milliseconds() >= SHOOTER_STEADY_MS) return;
            sleep(10);
        }
    }

    private void stopShooting() {
        if (pusherServo != null) pusherServo.setPower(0);
        if (intake != null) intake.setPower(0);
        if (shooter != null) shooter.setPower(0);
    }

    private int inchesToTicks(double inches) {
        return (int) Math.round((inches / (WHEEL_DIAMETER_INCHES * Math.PI)) * TICKS_PER_REV);
    }

    private void driveInches(double inches, double speed, double timeoutSeconds) {
        int t = inchesToTicks(inches);
        runToPosition(t, t, t, t, speed, timeoutSeconds);
    }

    // Positive = strafe right, negative = strafe left (mecanum)
    private void strafeInches(double inches, double speed, double timeoutSeconds) {
        int t = inchesToTicks(inches * STRAFE_CORRECTION);
        runToPosition(-t, t, t, -t, speed, timeoutSeconds);
    }

    private void runToPosition(int fl, int fr, int bl, int br, double speed, double timeoutSeconds) {
        if (frontLeft == null || frontRight == null || backLeft == null || backRight == null) return;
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
            telemetry.addData("Moving", "%d / %d ticks", frontLeft.getCurrentPosition(), fl);
            telemetry.update();
        }

        setDrivePower(0, 0, 0, 0);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void stopAll() {
        setDrivePower(0, 0, 0, 0);
        stopShooting();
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

    private void setDrivePower(double fl, double fr, double bl, double br) {
        if (frontLeft != null) frontLeft.setPower(fl);
        if (frontRight != null) frontRight.setPower(fr);
        if (backLeft != null) backLeft.setPower(bl);
        if (backRight != null) backRight.setPower(br);
    }
}