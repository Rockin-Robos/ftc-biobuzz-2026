package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Laasya File HW", group = "Competition")
public class laasyafilehw extends LinearOpMode {

    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;
    static final double STRAFE_CORRECTION = 1.1;

    // Park path (inches)
    static final double BACKUP_INCHES = 18.0;
    static final double STRAFE_LEFT_INCHES = 48.0;

    static final double DRIVE_SPEED = 0.7;
    static final double STRAFE_SPEED = 0.6;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        frontLeft = hardwareMap.tryGet(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.tryGet(DcMotor.class, "frontRight");
        backLeft = hardwareMap.tryGet(DcMotor.class, "backLeft");
        backRight = hardwareMap.tryGet(DcMotor.class, "backRight");

        if (frontLeft != null)
            frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        if (backLeft != null)
            backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        setMotorZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);

        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Programmer", "Laasya Gottipati");
            telemetry.addData("Status", "Ready - Laasya File HW");
            telemetry.addData("Drive Motors",
                    (frontLeft != null && frontRight != null
                    && backLeft != null && backRight != null)
                    ? "OK" : "MISSING");
            telemetry.update();
        }

        if (isStopRequested()) return;

        step("Back 18 inches");
        driveInches(-BACKUP_INCHES, DRIVE_SPEED, 2.5);

        step("Strafe left 48 inches");
        strafeInches(-STRAFE_LEFT_INCHES, STRAFE_SPEED, 4.0);

        step("Laasya File HW Complete");
        setDrivePower(0, 0, 0, 0);

        telemetry.addData("Status", "Autonomous Complete");
        telemetry.update();
    }

    private void step(String name) {
        telemetry.addData("Step", name);
        telemetry.update();
    }

    private int inchesToTicks(double inches) {
        return (int) Math.round(
                (inches / (WHEEL_DIAMETER_INCHES * Math.PI))
                * TICKS_PER_REV);
    }

    private void driveInches(double inches, double speed,
                             double timeoutSeconds) {
        int t = inchesToTicks(inches);
        runToPosition(t, t, t, t, speed, timeoutSeconds);
    }

    // Positive = strafe right, negative = strafe left
    private void strafeInches(double inches, double speed,
                              double timeoutSeconds) {
        int t = inchesToTicks(inches * STRAFE_CORRECTION);
        runToPosition(-t, t, t, -t, speed, timeoutSeconds);
    }

    private void runToPosition(int fl, int fr, int bl, int br,
                               double speed, double timeoutSeconds) {

        if (frontLeft == null || frontRight == null
                || backLeft == null || backRight == null) return;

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

            telemetry.addData("Moving", "%d / %d ticks",
                    frontLeft.getCurrentPosition(), fl);
            telemetry.update();
        }

        setDrivePower(0, 0, 0, 0);
        setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setMotorMode(DcMotor.RunMode mode) {
        if (frontLeft != null) frontLeft.setMode(mode);
        if (frontRight != null) frontRight.setMode(mode);
        if (backLeft != null) backLeft.setMode(mode);
        if (backRight != null) backRight.setMode(mode);
    }

    private void setMotorZeroPowerBehavior(
            DcMotor.ZeroPowerBehavior behavior) {
        if (frontLeft != null)
            frontLeft.setZeroPowerBehavior(behavior);
        if (frontRight != null)
            frontRight.setZeroPowerBehavior(behavior);
        if (backLeft != null)
            backLeft.setZeroPowerBehavior(behavior);
        if (backRight != null)
            backRight.setZeroPowerBehavior(behavior);
    }

    private void setDrivePower(double fl, double fr,
                               double bl, double br) {
        if (frontLeft != null) frontLeft.setPower(fl);
        if (frontRight != null) frontRight.setPower(fr);
        if (backLeft != null) backLeft.setPower(bl);
        if (backRight != null) backRight.setPower(br);
    }
}
