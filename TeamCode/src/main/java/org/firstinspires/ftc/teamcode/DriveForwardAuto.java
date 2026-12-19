package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Simple autonomous: drive straight forward for DRIVE_TIME_SECONDS, then stop.
 */
@Autonomous(name = "DriveForwardAuto", group = "Competition")
public class DriveForwardAuto extends LinearOpMode {

    // These must match the names in the active robot configuration.
    private static final String FRONT_LEFT_NAME = "frontLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_LEFT_NAME = "backLeft";
    private static final String BACK_RIGHT_NAME = "backRight";

    private static final double DRIVE_TIME_SECONDS = 0.2;
    private static final double DRIVE_POWER = 0.5;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        DcMotor backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);

        // Same directions as RegionalTeleOp / LeaveAuto so positive power drives forward.
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] motors = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addData("Status", "Ready - drive forward %.1f s", DRIVE_TIME_SECONDS);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        for (DcMotor motor : motors) {
            motor.setPower(DRIVE_POWER);
        }

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < DRIVE_TIME_SECONDS) {
            telemetry.addData("Step", "Driving forward %.2f / %.2f s", timer.seconds(), DRIVE_TIME_SECONDS);
            telemetry.update();
            idle();
        }

        for (DcMotor motor : motors) {
            motor.setPower(0.0);
        }

        telemetry.addData("Step", "Done");
        telemetry.update();
    }
}
