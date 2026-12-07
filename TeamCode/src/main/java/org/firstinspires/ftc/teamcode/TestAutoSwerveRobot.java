/*
package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(group = "BIOBUZZ", name = "SwerveRobot auto test at school")
public class TestAutoSwerveRobot extends LinearOpMode {
  private SwerveRobot robot = new SwerveRobot();
  private ElapsedTime timer = new ElapsedTime();

  @Override
  public void runOpMode() {
    robot.init(hardwareMap, telemetry);

    waitForStart();

    robot.zeroPods(Constants.LEFT_ZERO_POSITION, Constants.RIGHT_ZERO_POSITION);

    timer.reset();

    robot.driveAt(180, 4, 0.5);
    robot.setFlywheelTarget(Constants.FLYWHEEL_DEFAULT);
    
    Constants.WaitForMillis(2500);
    robot.setIntakePower(-0.5);  
    gate.setPosition(1.0);
    Constants.WaitForMillis(7500);
    robot.setIntakePower(0);
    robot.setFlywheelTarget(0);
    // add robot driveTo method to park
    
  }
}

*/

