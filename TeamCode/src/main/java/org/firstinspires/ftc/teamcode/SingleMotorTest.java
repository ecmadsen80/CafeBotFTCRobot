package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Single Motor Test", group = "Test")
public class SingleMotorTest extends LinearOpMode {

    private DcMotor intake;
    private DcMotorEx flyWheel1;
    private DcMotorEx flyWheel2;


    @Override
    public void runOpMode() {
        // Initialize the motor from the hardware map
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flyWheel1 = hardwareMap.get(DcMotorEx.class, "flywheelLeft");
        flyWheel2 = hardwareMap.get(DcMotorEx.class, "flywheelRight");
        flyWheel1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        flyWheel2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        flyWheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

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

            double flywheelPower = 0.0;
            if (gamepad1.right_bumper) {
                flywheelPower = 1.0;
            } else if (gamepad1.left_bumper) {
                flywheelPower = -1.0;
            }
            flyWheel1.setPower(flywheelPower);
            flyWheel2.setPower(flywheelPower);

            double flywheelVelocity = flyWheel1.getVelocity();

            intake.setPower(power);

            telemetry.addData("Intake Power", power);
            telemetry.addData("Flywheel Vel", (flywheelVelocity/ 28) * 60);
            telemetry.update();
        }
    }
}