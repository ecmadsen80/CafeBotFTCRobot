package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(group = "BIOBUZZ", name = "SwerveBot Auto")
public class SwerveBotAuto extends LinearOpMode {

    SwerveRobot robot = new SwerveRobot();
    DashboardVisualizer visualizer = new DashboardVisualizer(robot.getOdo());
    ElapsedTime time = new ElapsedTime();
    @Override
    public void runOpMode() {
        robot.init(hardwareMap, telemetry);

        waitForStart();
        robot.zeroPods(Constants.LEFT_ZERO_POSITION, Constants.RIGHT_ZERO_POSITION);
        telemetry.addLine("Starting auto");
        telemetry.update();
        //instead of handling all driving logic in the while loop, we only have the while loop for waiting when the
        //entire auto is finished.
        time.reset();
        telemetry.addLine("Turn to 0");
        telemetry.update();
        robot.turnRobotTo(0);
        while (time.milliseconds() < 1000) {

        }
        telemetry.addLine("Turn to 0");
        telemetry.update();
        robot.turnRobotTo(90);
        while (time.milliseconds() < 1000) {

        }
        telemetry.addLine("Turn to 0");
        telemetry.update();
        robot.turnRobotTo(180);
        while (time.milliseconds() < 1000) {

        }
        telemetry.addLine("Turn to 0");
        telemetry.update();
        robot.turnRobotTo(270);
        while (time.milliseconds() < 1000) {

        }
        telemetry.addLine("Turn to 0");
        telemetry.update();
        robot.turnRobotTo(0);
        while (time.milliseconds() < 1000) {

        }

        robot.driveTo(new Pose2D(DistanceUnit.INCH, 0, 48, AngleUnit.DEGREES, 90), 0.5);



    }

}
