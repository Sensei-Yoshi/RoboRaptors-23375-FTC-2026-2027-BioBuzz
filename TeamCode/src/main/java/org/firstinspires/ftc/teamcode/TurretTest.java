package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

/**
 * Finds the turret numbers for Teleop_Turret_basic. Only the turret moves. Gamepad 1:
 *   D-pad right / left - move the servo up / down by 0.01
 *   D-pad up / down    - move the servo up / down by 0.002
 *   Y                  - switch between normal and wide servo range (clears saved positions)
 *   A                  - save: turret points straight forward
 *   X                  - save: turret points TEST_ANGLE (45) degrees to the robot's left
 *   B                  - save: turret points TEST_ANGLE (45) degrees to the robot's right
 *   Left bumper        - save: lowest safe servo position
 *   Right bumper       - save: highest safe servo position
 *
 * Only one of X and B is needed if the turret can't reach both sides.
 */
@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends OpMode {

    private static final String TURRET_NAME = "turret";
    private static final double START_POSITION = 0.26; // same as RegionalTeleOp
    private static final double TEST_ANGLE = 45; // degrees from forward for X and B
    private static final double BIG_STEP = 0.01;
    private static final double SMALL_STEP = 0.002;

    // Servo signal lengths in microseconds. Wide gives a little more travel at each end.
    private static final PwmControl.PwmRange NORMAL_RANGE = new PwmControl.PwmRange(600, 2400);
    private static final PwmControl.PwmRange WIDE_RANGE = new PwmControl.PwmRange(500, 2500);

    private ServoImplEx turret;
    private boolean wide = false;
    private double requested = START_POSITION; // -1 to 1
    private double position = START_POSITION;  // what the servo gets: 0 to 1

    // Saved positions; null until the button is pressed.
    private Double forward;
    private Double left;
    private Double right;
    private Double lowest;
    private Double highest;

    @Override
    public void init() {
        turret = hardwareMap.get(ServoImplEx.class, TURRET_NAME);
        turret.setPwmRange(NORMAL_RANGE);

        telemetry.addData("Status", "Turret moves to %.2f when you press PLAY", START_POSITION);
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed()) requested += BIG_STEP;
        if (gamepad1.dpadLeftWasPressed()) requested -= BIG_STEP;
        if (gamepad1.dpadUpWasPressed()) requested += SMALL_STEP;
        if (gamepad1.dpadDownWasPressed()) requested -= SMALL_STEP;
        requested = Range.clip(requested, -1.0, 1.0);
        position = Range.clip(requested, 0.0, 1.0); // the SDK does this too

        if (gamepad1.yWasPressed()) {
            wide = !wide;
            turret.setPwmRange(wide ? WIDE_RANGE : NORMAL_RANGE);
            // The same number now means a different angle, so old saves are wrong.
            forward = left = right = lowest = highest = null;
        }
        turret.setPosition(position);

        if (gamepad1.aWasPressed()) forward = position;
        if (gamepad1.xWasPressed()) left = position;
        if (gamepad1.bWasPressed()) right = position;
        if (gamepad1.leftBumperWasPressed()) lowest = position;
        if (gamepad1.rightBumperWasPressed()) highest = position;

        telemetry.addData("Requested", "%.3f", requested);
        telemetry.addData("Servo gets", "%.3f", position);
        telemetry.addData("Y  range", wide ? "WIDE" : "normal");
        telemetry.addLine();
        telemetry.addData("A  forward", text(forward));
        telemetry.addData("X  left " + (int) TEST_ANGLE, text(left));
        telemetry.addData("B  right " + (int) TEST_ANGLE, text(right));
        telemetry.addData("LB lowest safe", text(lowest));
        telemetry.addData("RB highest safe", text(highest));
        telemetry.addLine();
        showResults();
        telemetry.update();
    }

    private void showResults() {
        // Servo change for a TEST_ANGLE turn to the left (counterclockwise).
        double leftTurn;
        if (left != null && right != null) {
            leftTurn = (left - right) / 2.0;
        } else if (forward != null && left != null) {
            leftTurn = left - forward;
        } else if (forward != null && right != null) {
            leftTurn = forward - right;
        } else {
            telemetry.addLine("Save A, plus X or B, to see the results");
            return;
        }

        if (Math.abs(leftTurn) < 0.01) {
            telemetry.addLine("Saved positions are too close together - save them again");
            return;
        }

        telemetry.addData("TURRET_CENTER", text(forward));
        telemetry.addData("TURRET_RANGE_DEG", "%.1f", TEST_ANGLE / Math.abs(leftTurn));
        telemetry.addData("TURRET_DIRECTION", leftTurn > 0 ? "1" : "-1");
    }

    private static String text(Double value) {
        return value == null ? "not saved" : String.format(java.util.Locale.US, "%.3f", value);
    }
}
