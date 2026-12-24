package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Double Drivers TeleOp", group = "Competition")
public class DoubledriversNovember14 extends LinearOpMode {

    // ================ SETTINGS ================
    static final double INTAKE_SERVO_POWER = 0.25;
    static final double PUSHER_POWER = 1;

    // Shooter target speeds in encoder ticks per second (max is about 2800).
    // Starting values = old power x 2800. REPLACE with the speeds you measure
    // on the Driver Hub ("Shooter actual") when shots score.
    static final double SHOOTER_VEL_A = 1500;   // was 0.60 power
    static final double SHOOTER_VEL_X = 1290;   // was 0.52 power (D6 wall shot)
    static final double SHOOTER_VEL_B = 1325;   // was 0.53 power
    static final double SHOOTER_VEL_Y = 1375;   // was 0.55 power

    static final double READY_TOLERANCE = 0.03; // "READY" when within 3% of target
    // ==========================================

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake;
    private DcMotorEx shooter;

    private CRServo leftIntakeServo, rightIntakeServo, pusherServo;

    // Toggle states
    private double intakePower = 0.0;
    private double shooterTarget = 0.0;   // ticks per second, 0 = off
    private int pusherDir = 0;

    // Previous button states (Driver 1)
    private boolean prevRightTrigger = false;
    private boolean prevLeftTrigger = false;

    // Previous button states (Driver 2)
    private boolean prevA = false;
    private boolean prevX = false;
    private boolean prevB = false;
    private boolean prevY = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    @Override
    public void runOpMode() {

        // =====================================
        // HARDWARE CONFIGURATION
        // =====================================

        frontLeft = hardwareMap.tryGet(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.tryGet(DcMotor.class, "frontRight");
        backLeft = hardwareMap.tryGet(DcMotor.class, "backLeft");
        backRight = hardwareMap.tryGet(DcMotor.class, "backRight");

        intake = hardwareMap.tryGet(DcMotor.class, "intake");
        shooter = hardwareMap.tryGet(DcMotorEx.class, "shooter");

        leftIntakeServo = hardwareMap.tryGet(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.tryGet(CRServo.class, "rightIntakeServo");
        pusherServo = hardwareMap.tryGet(CRServo.class, "pusherServo");


        // =====================================
        // MOTOR DIRECTIONS
        // =====================================

        if (frontLeft != null)
            frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        if (backLeft != null)
            backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        if (rightIntakeServo != null)
            rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        if (shooter != null) {
            shooter.setDirection(DcMotorSimple.Direction.FORWARD);
            // FLOAT = wheel coasts down gently when turned off (easier on the gears)
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Velocity control needs the encoder
            shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // =====================================
        // DEVICE CHECK
        // =====================================

        telemetry.addLine("DEVICE CHECK");
        showDeviceStatus();
        telemetry.addLine("Press PLAY to start");
        telemetry.update();

        waitForStart();


        // =====================================
        // MAIN LOOP
        // =====================================

        while (opModeIsActive()) {

            // =====================================
            // DRIVER 1: MECANUM DRIVE
            // =====================================

            double y = -gamepad1.left_stick_y;
            double x = 0.0;

            if (gamepad1.dpad_left) {
                x = -1.0;
            } else if (gamepad1.dpad_right) {
                x = 1.0;
            }

            double rx = gamepad1.right_stick_x;

            double denominator =
                    Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

            power(frontLeft, (y + x + rx) / denominator);
            power(backLeft, (y - x + rx) / denominator);
            power(frontRight, (y - x - rx) / denominator);
            power(backRight, (y + x - rx) / denominator);


            // =====================================
            // DRIVER 1: INTAKE MOTOR
            // =====================================

            boolean rightTriggerPressed = gamepad1.right_trigger > 0.5;
            boolean leftTriggerPressed = gamepad1.left_trigger > 0.5;

            if (rightTriggerPressed && !prevRightTrigger) {
                intakePower = (intakePower > 0.0) ? 0.0 : 1.0;
            }

            if (leftTriggerPressed && !prevLeftTrigger) {
                intakePower = (intakePower < 0.0) ? 0.0 : -1.0;
            }

            prevRightTrigger = rightTriggerPressed;
            prevLeftTrigger = leftTriggerPressed;

            power(intake, intakePower);


            // =====================================
            // DRIVER 2: SHOOTER (VELOCITY)
            // Press a button = spin to that speed.
            // Press a DIFFERENT button = switch speed directly.
            // Press the SAME button again = off (coasts down).
            // =====================================

            boolean aPressed = gamepad2.a && !prevA;
            boolean xPressed = gamepad2.x && !prevX;
            boolean bPressed = gamepad2.b && !prevB;
            boolean yPressed = gamepad2.y && !prevY;

            if (aPressed) {
                shooterTarget = (shooterTarget == SHOOTER_VEL_A) ? 0.0 : SHOOTER_VEL_A;
            } else if (xPressed) {
                shooterTarget = (shooterTarget == SHOOTER_VEL_X) ? 0.0 : SHOOTER_VEL_X;
            } else if (bPressed) {
                shooterTarget = (shooterTarget == SHOOTER_VEL_B) ? 0.0 : SHOOTER_VEL_B;
            } else if (yPressed) {
                shooterTarget = (shooterTarget == SHOOTER_VEL_Y) ? 0.0 : SHOOTER_VEL_Y;
            }

            prevA = gamepad2.a;
            prevX = gamepad2.x;
            prevB = gamepad2.b;
            prevY = gamepad2.y;

            double shooterActual = 0.0;
            boolean shooterReady = false;

            if (shooter != null) {
                if (shooterTarget > 0) {
                    shooter.setVelocity(shooterTarget);
                } else {
                    shooter.setPower(0);   // coast, don't brake
                }
                shooterActual = shooter.getVelocity();
                shooterReady = shooterTarget > 0
                        && Math.abs(shooterActual - shooterTarget) <= shooterTarget * READY_TOLERANCE;
            }


            // =====================================
            // DRIVER 1: INTAKE SERVOS
            // =====================================

            double leftServoPower = 0.0;
            double rightServoPower = 0.0;

            if (gamepad1.right_bumper) {
                leftServoPower = INTAKE_SERVO_POWER;
                rightServoPower = INTAKE_SERVO_POWER;
            } else if (gamepad1.left_bumper) {
                leftServoPower = -INTAKE_SERVO_POWER;
                rightServoPower = -INTAKE_SERVO_POWER;
            }

            if (gamepad1.left_stick_button) {
                leftServoPower = INTAKE_SERVO_POWER;
            }

            if (gamepad1.right_stick_button) {
                rightServoPower = INTAKE_SERVO_POWER;
            }

            power(leftIntakeServo, leftServoPower);
            power(rightIntakeServo, rightServoPower);


            // =====================================
            // DRIVER 2: PUSHER SERVO
            // =====================================

            boolean dpadUpPressed = gamepad2.dpad_up;
            boolean dpadDownPressed = gamepad2.dpad_down;

            if (dpadUpPressed && !prevDpadUp) {
                pusherDir = (pusherDir == -1) ? 0 : -1;
            } else if (dpadDownPressed && !prevDpadDown) {
                pusherDir = (pusherDir == 1) ? 0 : 1;
            }

            prevDpadUp = dpadUpPressed;
            prevDpadDown = dpadDownPressed;

            power(pusherServo, pusherDir * PUSHER_POWER);


            // =====================================
            // TELEMETRY
            // =====================================

            telemetry.addData("SHOOTER", shooterTarget == 0 ? "OFF"
                    : (shooterReady ? "READY" : "spinning up..."));
            telemetry.addData("Shooter target", "%.0f ticks/s", shooterTarget);
            telemetry.addData("Shooter actual", "%.0f ticks/s", shooterActual);
            telemetry.addData("Intake motor", "%.2f", intakePower);
            telemetry.addData("Left intake servo", "%.2f", leftServoPower);
            telemetry.addData("Right intake servo", "%.2f", rightServoPower);
            telemetry.addData("Pusher", pusherDir == -1 ? "REVERSE" : (pusherDir == 1 ? "FORWARD" : "STOPPED"));

            telemetry.addLine("");
            showDeviceStatus();
            telemetry.update();
        }
    }


    // =====================================
    // SAFE MOTOR/SERVO POWER
    // =====================================

    private void power(DcMotorSimple device, double p) {
        if (device != null) {
            device.setPower(p);
        }
    }


    // =====================================
    // DEVICE STATUS
    // =====================================

    private void showDeviceStatus() {
        status("frontLeft", frontLeft);
        status("frontRight", frontRight);
        status("backLeft", backLeft);
        status("backRight", backRight);

        status("intake", intake);
        status("shooter", shooter);

        status("leftIntakeServo", leftIntakeServo);
        status("rightIntakeServo", rightIntakeServo);
        status("pusherServo", pusherServo);
    }

    private void status(String name, Object device) {
        telemetry.addData(
                name,
                device == null ? "MISSING (check config)" : "OK");
    }
}