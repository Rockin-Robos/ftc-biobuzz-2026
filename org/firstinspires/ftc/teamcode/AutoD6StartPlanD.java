package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "AutoD6StartPlanD", group = "Competition")
public class AutoD6StartPlanD extends LinearOpMode {

    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;

    // ---- Shooter ----
    static final double SHOOTER_VELOCITY = 1250;        // ticks per second
    static final double SHOOTER_READY_TOLERANCE = 60;   // "at speed" window
    static final int SHOOTER_STEADY_MS = 300;           // must stay at speed this long before feeding
    static final int SHOOTER_SPINUP_MAX_MS = 2000;      // feed anyway after this long
    static final double PUSHER_POWER = -1.0;
    static final double FEED_INTAKE_POWER = 0.4;        // intake helps move balls up while feeding


    // ---- Speeds ----
    static final double DRIVE_SPEED = 0.7;
    static final double FAST_SPEED = 0.9;
    static final double SLOW_SPEED = 0.2;
    static final double STRAFE_SPEED = 0.6;

    // ---- Sequence (inches / milliseconds) - tune on the field ----
    static final int SHOOT_MS = 10000;                   // shoot from the start spot
    static final double SHAKE_BACK_INCHES = 6.0;        // fast back, still shooting
    static final double SHAKE_FORWARD_INCHES = 8.0;     // slow forward, still shooting
    static final int SECOND_SHOOT_MS = 2000;            // shoot a bit more after moving forward
    static final double BACK_OFF_INCHES = 12.0;
    static final double STRAFE_RIGHT_INCHES = 36.0;
    static final double FINAL_BACKUP_INCHES = 65.0;
    static final double FINAL_STRAFE_RIGHT_INCHES = 12.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx shooter;
    private DcMotor intake;
    private CRServo pusherServo;
    private CRServo rightIntakeServo;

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
        rightIntakeServo = hardwareMap.tryGet(CRServo.class, "rightIntakeServo");

        if (frontLeft != null) frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (backLeft != null) backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        if (shooter != null) {
            shooter.setDirection(DcMotorSimple.Direction.FORWARD);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (rightIntakeServo != null) rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Status", "Ready - AutoD6ShootPark");
            telemetry.addData("Drive motors", (frontLeft != null && frontRight != null
                    && backLeft != null && backRight != null) ? "OK" : "MISSING");
            telemetry.addData("Shooter", shooter != null ? "OK" : "MISSING");
            telemetry.addData("Pusher", pusherServo != null ? "OK" : "MISSING");
            telemetry.addData("Intake", intake != null ? "OK" : "MISSING");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // 1. Spin up and shoot for 7 s
        spinUpShooter();
        step("Shooting");
        startFeeding();
        sleep(SHOOT_MS);

        // 2. Still shooting: fast back 6", slow forward 8"
        step("Back 6 in (still shooting)");
        driveInches(-SHAKE_BACK_INCHES, FAST_SPEED, 1.5);
        step("Forward 8 in slowly (still shooting)");
        driveInches(SHAKE_FORWARD_INCHES, SLOW_SPEED, 3.0);

        // 3. Shoot 2 more seconds, then stop shooting
        step("Shooting (2 more s)");
        sleep(SECOND_SHOOT_MS);
        stopFeeding();
        if (shooter != null) shooter.setPower(0);

        // 4. Back 12", strafe right 36"
        step("Back 12 in");
        driveInches(-BACK_OFF_INCHES, DRIVE_SPEED, 2.0);
        step("Strafe right 36 in");
        strafeInches(STRAFE_RIGHT_INCHES, STRAFE_SPEED, 3.0);

        // 5. Park: back 65", strafe right 25"
        step("Back 65 in");
        driveInches(-FINAL_BACKUP_INCHES, DRIVE_SPEED, 4.0);
        step("Strafe right 25 in");
        strafeInches(FINAL_STRAFE_RIGHT_INCHES, STRAFE_SPEED, 2.5);

        step("AutoD6ShootPark Complete");
        stopAll();
    }

    private void step(String name) {
        telemetry.addData("Step", name);
        telemetry.update();
    }

    private void spinUpShooter() {
        if (shooter == null || !opModeIsActive()) return;
        step("Spinning up");
        shooter.setVelocity(SHOOTER_VELOCITY);
        waitForSteadyShooter(SHOOTER_SPINUP_MAX_MS);
    }

    // Waits until the shooter has stayed near the target speed for SHOOTER_STEADY_MS,
    // or until maxMs has passed.
    private void waitForSteadyShooter(int maxMs) {
        if (shooter == null) return;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime inRange = new ElapsedTime();
        boolean wasInRange = false;
        while (opModeIsActive() && timer.milliseconds() < maxMs) {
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

    private void startFeeding() {
        if (pusherServo != null) pusherServo.setPower(PUSHER_POWER);
        if (intake != null) intake.setPower(FEED_INTAKE_POWER);
    }

    private void stopFeeding() {
        if (pusherServo != null) pusherServo.setPower(0);
        if (intake != null) intake.setPower(0);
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
        int t = inchesToTicks(inches * 1.1);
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
        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
        if (pusherServo != null) pusherServo.setPower(0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(0);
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