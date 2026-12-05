package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "auto test")
public class autoTest extends LinearOpMode {
    // preset positions
    private double left = Math.toRadians(180);
    private double right = Math.toRadians(0);
    private double up = Math.toRadians(90);
    private double down = Math.toRadians(-90);
    private Vector2d rightHive = new Vector2d(60, -12);
    private Vector2d leftHive = new Vector2d(-60, -12);
    private Vector2d backFlower = new Vector2d(24, -48);
    private Vector2d rightFlower = new Vector2d(-63, -12);
    private Vector2d leftFlower = new Vector2d(-50, -24);
    private Vector2d topFlower = new Vector2d(-63, -12);
    private void add(Pose2d pose) {
        telemetry.addData("position x", pose.position.x);
        telemetry.addData("position y", pose.position.y);
        telemetry.update();
    }
    @Override
    public void runOpMode() throws InterruptedException {
        subsystems.initAuto(hardwareMap, "red");
        Pose2d beginPose = new Pose2d(63, -12, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);

        // Auto pathing
        Action firstCycle = drive.actionBuilder(beginPose)
                .strafeToLinearHeading(backFlower, Math.toRadians(-90))
                .build();

        waitForStart();

        Actions.runBlocking(firstCycle);
        add(drive.localizer.getPose());
        sleep(3000);
    }
}

