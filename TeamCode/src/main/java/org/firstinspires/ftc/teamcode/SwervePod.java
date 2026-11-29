package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class SwervePod {
    private DcMotorEx turn;
    private DcMotor drive;
    private AbsoluteEncoderDriver encoder;

    public void init(HardwareMap hw, String t, String d, String e) {
        turn = hw.get(DcMotorEx.class, t);
        drive = hw.get(DcMotor.class, d);
        encoder = hw.get(AbsoluteEncoderDriver.class, e);
        calibrate();
    }

    public void setBrakingMode(DcMotor.ZeroPowerBehavior b) {
        drive.setZeroPowerBehavior(b);
    }
    public void zero(double zeroAngle) {
        turn.setPower(1.0);


        //Wheel alignment code
        encoder.update();
        double currentAngle = encoder.getAngle();

        double angleError = ((zeroAngle - currentAngle + 540) % 360) - 180;
        int deltaTicks = (int) Math.round(angleError / 360.0 * Constants.GOBILDA_ENCODER_TICKS);

        turn.setTargetPosition(turn.getCurrentPosition() - deltaTicks);
        turn.setVelocity(Constants.TURN_VELOCITY);

        while ((turn.isBusy())) { //|| !gamepad1.yWasPressed()) { this bit of code halts the program until y is pushed. Was there for troubleshooting

        }

        turn.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turn.setTargetPosition(0);
        turn.setMode(DcMotor.RunMode.RUN_TO_POSITION);

    }

    public boolean isBusy() {return turn.isBusy(); }
    public void setTurnPower(double power) {
        turn.setPower(power);
    }



    public void setDrive(double power) {
        drive.setPower(power);
    }
    public void calibrate() {

        turn.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turn.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turn.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turn.setTargetPosition(0);
        turn.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turn.setVelocity(3000);
    }

    public void resetTurn() {
        turn.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turn.setTargetPosition(0);
        turn.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }

    public void setAngle(int ticks) {
        turn.setTargetPosition(ticks);
    }

    public double getEncoderAngle() {
        encoder.update();
        return encoder.getAngle();
    }

    public int getMotorAngle() {
        return drive.getCurrentPosition();
    }

}
