package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Single Motor Test", group = "Test")
public class SingleMotorTest extends LinearOpMode {

    private DcMotor intake;

    @Override
    public void runOpMode() {
        // Initialize the motor from the hardware map
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData(">", "Initialized. Press Play.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double power = 0.0;

            // Right trigger moves motor in one direction at full power
            if (gamepad1.right_trigger > 0.1) {
                power = 1.0;
            }
            // Left trigger moves motor in the opposite direction at full power
            else if (gamepad1.left_trigger > 0.1) {
                power = -1.0;
            }

            intake.setPower(power);

            telemetry.addData("Intake Power", power);
            telemetry.update();
        }
    }
}