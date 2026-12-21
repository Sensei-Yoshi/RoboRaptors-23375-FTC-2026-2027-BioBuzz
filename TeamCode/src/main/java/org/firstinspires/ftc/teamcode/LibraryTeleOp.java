package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Library driver-controlled op mode (copy of Regional TeleOp with limits).
 * All controls are on gamepad 1:
 *   Left stick  - drive forward/backward, strafe side to side, and any angle in between
 *   Right stick - turn (left/right)
 *   A           - toggle intake in
 *   B           - toggle intake out
 *   X           - shoot: spins up the flywheel and opens the gate; press again to stop the flywheel
 *   Right trigger - close the gate
 *   D-pad up/down    - raise/lower shooter speed by a big step
 *   D-pad right/left - raise/lower shooter speed by a small step
 *
 * The gate opens when the match starts. Drive speed is capped at DRIVE_SPEED_LIMIT
 * and intake power at INTAKE_POWER.
 * The turret servo is commanded once when the match starts and never moves after that.
 * Servos are not commanded during init, so the robot stays still until PLAY is pressed.
 */
@TeleOp(name = "Library TeleOp", group = "Competition")
public class LibraryTeleOp extends OpMode {

    // These must match the names in the active robot configuration.
    private static final String FRONT_LEFT_NAME = "frontLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_LEFT_NAME = "backLeft";
    private static final String BACK_RIGHT_NAME = "backRight";
    private static final String INTAKE_NAME = "intake";
    private static final String SHOOT_NAME = "shoot";
    private static final String GATE_NAME = "servo";
    private static final String TURRET_NAME = "turret";
    private static final String LIGHT_NAME = "light";

    private static final double INTAKE_POWER = 0.8;

    // Maximum drive motor power (0 to 1).
    private static final double DRIVE_SPEED_LIMIT = 0.5;

    // How far the right trigger must be pulled to close the gate.
    private static final double TRIGGER_THRESHOLD = 0.5;

    // Gate positions measured with the Motor Toggle Test op mode.
    private static final double GATE_CLOSED = 0.48;
    private static final double GATE_OPEN = 0.55;

    // PWM indicator light position, set once at PLAY and held for the whole match.
    private static final double LIGHT_POSITION = 0.81;

    // TODO: set this to the position that points the turret where you want it.
    private static final double TURRET_POSITION = 0.26;

    // Shoot motor speed in encoder ticks per second.
    // TODO: tune on the robot. These assume a 6000 RPM motor with 28 ticks per
    // revolution (2800 ticks/sec at full speed). F is about 32767 / max ticks per sec.
    private static final double SHOOT_VELOCITY = 1280;
    // D-pad speed adjustment, in ticks per second.
    private static final double SHOOT_STEP_BIG = 50;
    private static final double SHOOT_STEP_SMALL = 10;
    private static final double SHOOT_VELOCITY_MIN = 0;
    private static final double SHOOT_VELOCITY_MAX = 2800;
    private static final double SHOOT_P = 10.0;
    private static final double SHOOT_I = 3.0;
    private static final double SHOOT_D = 0.0;
    private static final double SHOOT_F = 11.7;

    private enum IntakeState { OFF, IN, OUT }

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor intake;
    private DcMotorEx shoot;
    private Servo gate;
    private Servo turret;
    private Servo light;

    private IntakeState intakeState = IntakeState.OFF;
    private boolean shootOn = false;
    private double shootVelocity = SHOOT_VELOCITY;
    private boolean gateOpen = false;

    @Override
    public void init() {
        frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);

        // The left side is mounted mirrored, so it runs reversed to drive forward.
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[] {frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            //hi
        }

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // DcMotorEx gives access to setVelocity() and the built-in velocity PIDF loop.
        // FLOAT lets the flywheel coast down instead of braking hard.
        shoot = hardwareMap.get(DcMotorEx.class, SHOOT_NAME);
        shoot.setDirection(DcMotorSimple.Direction.FORWARD);
        shoot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shoot.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shoot.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, 5, 20));
        gate = hardwareMap.get(Servo.class, GATE_NAME);
        turret = hardwareMap.get(Servo.class, TURRET_NAME);
        light = hardwareMap.get(Servo.class, LIGHT_NAME);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        // The only turret command in this op mode; the servo holds this position.
        turret.setPosition(TURRET_POSITION);
        light.setPosition(LIGHT_POSITION);
        setGate(true);

        // Discard presses from before PLAY (such as Start + A to assign the gamepad)
        // so nothing switches on by itself on the first loop.
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
    }

    @Override
    public void loop() {
        drive();
        updateIntake();
        updateShooter();
        updateGate();

        telemetry.addData("Intake", intakeState);
        telemetry.addData("Shooter", shootOn ? "ON" : "OFF");
        telemetry.addData("Shooter Target", "%.0f ticks/sec", shootOn ? shootVelocity : 0.0);
        telemetry.addData("Shooter Set Speed", "%.0f ticks/sec (D-pad to adjust)", shootVelocity);
        telemetry.addData("Shooter Velocity", "%.0f ticks/sec", shoot.getVelocity());
        telemetry.addData("Gate", gateOpen ? "OPEN" : "CLOSED");
        telemetry.addData("Turret", "%.2f", turret.getPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        intake.setPower(0.0);
        shoot.setPower(0.0);
    }

    private void drive() {
        double y = -gamepad1.left_stick_y; // Remember, Y stick value is reversed
        double x = gamepad1.left_stick_x; // Counteract imperfect strafing
        double rx = gamepad1.right_stick_x;


        // Scale everything down together so a combined move keeps its direction
        // instead of clipping at full power.

        //frontRight.setPower(1);
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPower = (y + x + rx) / denominator;
        double backLeftPower = (y - x + rx) / denominator;
        double frontRightPower = (y - x - rx) / denominator;
        double backRightPower = (y + x - rx) / denominator;

        frontLeft.setPower(frontLeftPower * DRIVE_SPEED_LIMIT);
        backLeft.setPower(backLeftPower * DRIVE_SPEED_LIMIT);
        frontRight.setPower(frontRightPower * DRIVE_SPEED_LIMIT);
        backRight.setPower(backRightPower * DRIVE_SPEED_LIMIT);
    }

    private void updateIntake() {
        // Pressing the active direction again stops the intake. Pressing the other
        // direction switches straight to it.
        if (gamepad1.aWasPressed()) {
            intakeState = intakeState == IntakeState.IN ? IntakeState.OFF : IntakeState.IN;
        }
        if (gamepad1.bWasPressed()) {
            intakeState = intakeState == IntakeState.OUT ? IntakeState.OFF : IntakeState.OUT;
        }

        switch (intakeState) {
            case IN:
                intake.setPower(INTAKE_POWER);
                break;
            case OUT:
                intake.setPower(-INTAKE_POWER);
                break;
            default:
                intake.setPower(0.0);
                break;
        }
    }

    private void updateShooter() {
        double change = 0.0;
        if (gamepad1.dpadUpWasPressed()) change += SHOOT_STEP_BIG;
        if (gamepad1.dpadDownWasPressed()) change -= SHOOT_STEP_BIG;
        if (gamepad1.dpadRightWasPressed()) change += SHOOT_STEP_SMALL;
        if (gamepad1.dpadLeftWasPressed()) change -= SHOOT_STEP_SMALL;

        if (change != 0.0) {
            shootVelocity = Math.max(SHOOT_VELOCITY_MIN,
                    Math.min(SHOOT_VELOCITY_MAX, shootVelocity + change));
            // Apply right away if the flywheel is already spinning.
            if (shootOn) {
                shoot.setVelocity(shootVelocity);
            }
        }

        // One button to shoot: X spins up the flywheel and opens the gate.
        if (gamepad1.xWasPressed()) {
            shootOn = !shootOn;
            if (shootOn) {
                shoot.setVelocity(shootVelocity);
                setGate(true);
            } else {
                shoot.setPower(0.0);
            }
        }
    }

    private void updateGate() {
        // Right trigger closes the gate. X (shoot) opens it again.
        if (gamepad1.right_trigger > TRIGGER_THRESHOLD && gateOpen) {
            setGate(false);
        }
    }

    // Moves the gate.
    private void setGate(boolean open) {
        gateOpen = open;
        gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
    }
}
