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
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Regional driver-controlled op mode. All controls are on gamepad 1:
 *   Left stick    - drive forward/backward and strafe
 *   Right stick   - turn
 *   A             - toggle intake in
 *   B             - toggle intake out
 *   X             - toggle shoot motor on/off (velocity controlled)
 *   Y             - toggle gate open/closed
 *   Right trigger - open the gate long enough to shoot all 4 balls, then close it
 *   Left trigger  - toggle flower up/down
 *   D-pad left / right - nudge the turret aim 1 degree left / right
 *
 * Shooter, gate, intake and flower settings are the same as RegionalTeleOp.
 *
 * The turret servo always aims at whichever red hive point is closer to the robot,
 * using the robot pose from PedroPathing.
 */
@TeleOp(name = "Teleop_Turret_basic", group = "Competition")
public class Teleop_Turret_basic extends OpMode {

    private static final String INTAKE_NAME = "intake";
    private static final String SHOOT_NAME = "shoot";
    private static final String GATE_NAME = "servo";
    private static final String TURRET_NAME = "turret";
    // The flower servo is still named "light" in the robot configuration.
    private static final String FLOWER_NAME = "light";

    private static final double INTAKE_POWER = 1;
    private static final double GATE_CLOSED = 0.55;
    private static final double GATE_OPEN = 0.48;
    // How long the gate stays open when you press the right trigger (seconds).
    private static final double GATE_OPEN_TIME = 1.15;

    private static final double FLOWER_DOWN = 0.38;
    private static final double FLOWER_UP = 0.81;

    // How far a trigger must be pulled to count as pressed.
    private static final double TRIGGER_THRESHOLD = 0.5;

    // Turret aiming
    // Red hive positions
    private static final double HIVE_X = 58;
    private static final double HIVE_Y = 57;

    private static final double HIVE_X2 = 57;
    private static final double HIVE_Y2 = 83;

    // The other hive must be this many inches closer before the turret switches.
    private static final double HIVE_SWITCH_MARGIN = 4;

    private static final Pose START_POSE = new Pose(9.1, 8.8, Math.toRadians(90));

    // Normal servo range, the same as TurretTest before Y is pressed.
    private static final PwmControl.PwmRange TURRET_PWM_RANGE = new PwmControl.PwmRange(600, 2400);

    // Measured with TurretTest in normal range. TODO: measure again after reprogramming the servo.
    private static final double TURRET_CENTER = 0.480;     // servo position when the turret faces forward
    private static final double TURRET_RANGE_DEG = 126.8;  // degrees the turret turns for servo 0 -> 1
    private static final double TURRET_DIRECTION = 1;      // higher servo position = turret turns left
    // The turret never goes past these: about 61 degrees right and 45 degrees left.
    private static final double TURRET_MIN = 0.0;
    private static final double TURRET_MAX = 0.830;
    // Aim correction in degrees, positive = left. The D-pad changes it while driving;
    // put the value that works here to keep it.
    private static final double TURRET_TRIM_DEG = 2;
    private static final double TURRET_TRIM_STEP_DEG = 1;
    // Angle changes smaller than this are ignored so the servo doesn't jitter.
    private static final double TURRET_DEADBAND_DEG = 0.5;

    // Shoot motor speed in encoder ticks per second.
    private static final double SHOOT_VELOCITY = 1370;

    private enum IntakeState { OFF, IN, OUT }

    private Follower follower;
    private DcMotor intake;
    private DcMotorEx shoot;
    private Servo gate;
    private ServoImplEx turret;
    private Servo flower;

    private IntakeState intakeState = IntakeState.OFF;
    private boolean shootOn = false;
    private boolean gateOpen = false;
    private String turretStatus = "";
    private double turretTrimDeg = TURRET_TRIM_DEG;
    private double lastTurretPosition = -1; // last position sent; -1 = none yet
    private boolean aimingAtSecondHive = false;

    private final ElapsedTime gateTimer = new ElapsedTime();
    private boolean autoGate = false;

    private boolean flowerUp = true;
    private boolean leftTriggerWasDown = false;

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
        shoot.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, 5, 20));

        gate = hardwareMap.get(Servo.class, GATE_NAME);
        turret = hardwareMap.get(ServoImplEx.class, TURRET_NAME);
        turret.setPwmRange(TURRET_PWM_RANGE);
        flower = hardwareMap.get(Servo.class, FLOWER_NAME);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        flower.setPosition(FLOWER_UP);
        gate.setPosition(GATE_CLOSED);

        // Discard presses from before PLAY.
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();
        gamepad1.yWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
        leftTriggerWasDown = gamepad1.left_trigger > TRIGGER_THRESHOLD;
    }

    @Override
    public void loop() {
        drive();
        aimTurret();
        updateIntake();
        updateShooter();
        updateGate();
        updateRightTrigger();
        updateFlower();

        Pose pose = follower.pose();
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.0f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret servo", "%.3f", lastTurretPosition);
        telemetry.addData("Turret trim", "%.0f deg", turretTrimDeg);
        telemetry.addData("Turret", turretStatus);
        telemetry.addData("Shooter", shootOn ? "ON" : "OFF");
        telemetry.addData("Shooter Target", "%.0f ticks/sec", shootOn ? SHOOT_VELOCITY : 0.0);
        telemetry.addData("Shooter Velocity", "%.0f ticks/sec", shoot.getVelocity());
        telemetry.addData("Gate", gateOpen ? "OPEN" : "CLOSED");
        telemetry.addData("Flower", flowerUp ? "UP" : "DOWN");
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
        if (gamepad1.dpadLeftWasPressed()) turretTrimDeg += TURRET_TRIM_STEP_DEG;
        if (gamepad1.dpadRightWasPressed()) turretTrimDeg -= TURRET_TRIM_STEP_DEG;

        Pose pose = follower.pose();

        // Distance from the robot to each hive point
        double distance1 = Math.hypot(HIVE_X - pose.x(), HIVE_Y - pose.y());
        double distance2 = Math.hypot(HIVE_X2 - pose.x(), HIVE_Y2 - pose.y());

        // Switch only when the other one is clearly closer
        if (aimingAtSecondHive && distance1 < distance2 - HIVE_SWITCH_MARGIN) {
            aimingAtSecondHive = false;
        } else if (!aimingAtSecondHive && distance2 < distance1 - HIVE_SWITCH_MARGIN) {
            aimingAtSecondHive = true;
        }

        double targetX = aimingAtSecondHive ? HIVE_X2 : HIVE_X;
        double targetY = aimingAtSecondHive ? HIVE_Y2 : HIVE_Y;

        // Angle to the chosen hive, relative to the robot's front, wrapped to -180..180
        double relative = Math.atan2(targetY - pose.y(), targetX - pose.x()) - pose.heading();
        relative = Math.atan2(Math.sin(relative), Math.cos(relative));

        // Turn the angle into a servo position
        double position = TURRET_CENTER + TURRET_DIRECTION
                * (Math.toDegrees(relative) + turretTrimDeg) / TURRET_RANGE_DEG;
        double target = Range.clip(position, TURRET_MIN, TURRET_MAX);
        if (lastTurretPosition < 0
                || Math.abs(target - lastTurretPosition) > TURRET_DEADBAND_DEG / TURRET_RANGE_DEG) {
            turret.setPosition(target);
            lastTurretPosition = target;
        }

        String hive = aimingAtSecondHive ? "Hive 2: " : "Hive 1: ";
        if (position >= TURRET_MIN && position <= TURRET_MAX) {
            turretStatus = hive + "in range";
        } else {
            turretStatus = hive + (relative > 0 ? "TURN ROBOT LEFT" : "TURN ROBOT RIGHT");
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
            autoGate = false; // Y takes over from the right trigger's timer
            gateOpen = !gateOpen;
            gate.setPosition(gateOpen ? GATE_OPEN : GATE_CLOSED);
        }
    }

    private void updateRightTrigger() {
        // Right trigger opens the gate to shoot all 4 balls
        if (gamepad1.right_trigger > TRIGGER_THRESHOLD && !autoGate) {
            autoGate = true;
            gateOpen = true;
            gate.setPosition(GATE_OPEN);
            gateTimer.reset();
        }

        // After the time is up, close the gate again
        if (autoGate && gateTimer.seconds() > GATE_OPEN_TIME) {
            autoGate = false;
            gateOpen = false;
            gate.setPosition(GATE_CLOSED);
        }
    }

    private void updateFlower() {
        // Only acts on the pull, so holding the trigger down does not keep flipping it.
        boolean leftTriggerDown = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        if (leftTriggerDown && !leftTriggerWasDown) {
            flowerUp = !flowerUp;
            flower.setPosition(flowerUp ? FLOWER_UP : FLOWER_DOWN);
        }
        leftTriggerWasDown = leftTriggerDown;
    }
}