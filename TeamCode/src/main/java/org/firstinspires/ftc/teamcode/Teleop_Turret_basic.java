package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Regional driver-controlled op mode. All controls are on gamepad 1:
 *   Left stick  - drive forward/backward and strafe
 *   Right stick - turn
 *   A           - toggle intake in
 *   B           - toggle intake out
 *   X           - toggle shoot motor on/off (velocity controlled)
 *   Y           - toggle gate open/closed
 *
 * The turret servo always aims at the blue hive using the robot pose from PedroPathing.
 */
@TeleOp(name = "Teleop_Turret_basic", group = "Competition")
public class Teleop_Turret_basic extends OpMode {

    private static final String INTAKE_NAME = "intake";
    private static final String SHOOT_NAME = "shoot";
    private static final String GATE_NAME = "servo";
    private static final String TURRET_NAME = "turret";

    private static final double INTAKE_POWER = 0.6;
    private static final double GATE_CLOSED = 0.55; // same as RegionalTeleOp
    private static final double GATE_OPEN = 0.48;

    // Turret aiming
    // Blue hive position
    private static final double HIVE_X = 84.75;
    private static final double HIVE_Y = 80.75;

    private static final Pose START_POSE = new Pose(82.7, 133.2, Math.toRadians(270));

    // Normal servo range, the same as TurretTest before Y is pressed.
    private static final PwmControl.PwmRange TURRET_PWM_RANGE = new PwmControl.PwmRange(600, 2400);

    // Measured with TurretTest in normal range. TODO: measure again after reprogramming the servo.
    private static final double TURRET_CENTER = 0.480;     // servo position when the turret faces forward
    private static final double TURRET_RANGE_DEG = 126.8;  // degrees the turret turns for servo 0 -> 1
    private static final double TURRET_DIRECTION = 1;      // higher servo position = turret turns left
    // The turret never goes past these: 45 degrees right and 45 degrees left.
    private static final double TURRET_MIN = 0.120;
    private static final double TURRET_MAX = 0.830;

    // Shoot motor speed in encoder ticks per second.
    private static final double SHOOT_VELOCITY = 1390;

    private enum IntakeState { OFF, IN, OUT }

    private Follower follower;
    private DcMotor intake;
    private DcMotorEx shoot;
    private Servo gate;
    private ServoImplEx turret;

    private IntakeState intakeState = IntakeState.OFF;
    private boolean shootOn = false;
    private boolean gateOpen = false;
    private String turretStatus = "";

    @Override
    public void init() {
        // PedroPathing drives the motors (names and directions are in pedro/Constants.java).
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shoot = hardwareMap.get(DcMotorEx.class, SHOOT_NAME);
        shoot.setDirection(DcMotorSimple.Direction.FORWARD);
        shoot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shoot.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shoot.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, 5, 10));

        gate = hardwareMap.get(Servo.class, GATE_NAME);
        turret = hardwareMap.get(ServoImplEx.class, TURRET_NAME);
        turret.setPwmRange(TURRET_PWM_RANGE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        gate.setPosition(GATE_CLOSED);

        // Discard presses from before PLAY.
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();
        gamepad1.yWasPressed();
    }

    @Override
    public void loop() {
        drive();
        aimTurret();
        updateIntake();
        updateShooter();
        updateGate();

        Pose pose = follower.pose();
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.0f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret servo", "%.2f", turret.getPosition());
        telemetry.addData("Turret", turretStatus);
        telemetry.addData("Shooter", shootOn ? "ON" : "OFF");
        telemetry.addData("Gate", gateOpen ? "OPEN" : "CLOSED");
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.setPower(0.0);
        shoot.setPower(0.0);
    }

    private void drive() {
        double forward = -gamepad1.left_stick_y;
        double lateral = gamepad1.left_stick_x * 1.1; // counteract imperfect strafing
        double turn = gamepad1.right_stick_x;

        // Robot-centric drive through Pedro. Pedro counts left strafe and counterclockwise
        // turn as positive, which is the opposite of the sticks, so both are negated.
        follower.manual(forward, -lateral, -turn);
        follower.update(); // updates the pose and drives the motors
    }

    private void aimTurret() {
        Pose pose = follower.pose();

        // Direction from the robot to the hive on the field
        double angleToHive = Math.atan2(HIVE_Y - pose.y(), HIVE_X - pose.x());

        // Turn that into an angle relative to the robot's front, wrapped to -180..180
        double relative = angleToHive - pose.heading();
        relative = Math.atan2(Math.sin(relative), Math.cos(relative));

        // Turn the angle into a servo position
        double position = TURRET_CENTER + TURRET_DIRECTION * Math.toDegrees(relative) / TURRET_RANGE_DEG;
        turret.setPosition(Range.clip(position, TURRET_MIN, TURRET_MAX));

        if (position >= TURRET_MIN && position <= TURRET_MAX) {
            turretStatus = "in range";
        } else {
            turretStatus = relative > 0 ? "TURN ROBOT LEFT" : "TURN ROBOT RIGHT";
        }
    }

    private void updateIntake() {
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
        if (gamepad1.xWasPressed()) {
            shootOn = !shootOn;
            if (shootOn) {
                shoot.setVelocity(SHOOT_VELOCITY);
            } else {
                shoot.setPower(0.0);
            }
        }
    }

    private void updateGate() {
        if (gamepad1.yWasPressed()) {
            gateOpen = !gateOpen;
            gate.setPosition(gateOpen ? GATE_OPEN : GATE_CLOSED);
        }
    }
}