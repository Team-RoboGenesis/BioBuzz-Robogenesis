package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "static red auto")
public class staticRedAuto extends LinearOpMode {
    // preset positions
    private double left = Math.toRadians(180);
    private double right = Math.toRadians(0);
    private double up = Math.toRadians(90);
    private double down = Math.toRadians(-90);
    private Vector2d rightHive = new Vector2d(60, -12);
    private Vector2d leftHive = new Vector2d(-60, -12);
    private Vector2d backFlower = new Vector2d(24, -50);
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
                .stopAndAdd(() -> add(drive.localizer.getPose()))
                // intake from flower
                .strafeToLinearHeading(backFlower, Math.toRadians(-90))
                .stopAndAdd(() -> add(drive.localizer.getPose()))
                .stopAndAdd(subsystems::startIntake)
                .stopAndAdd(subsystems::alternateFlowerIntake)
                .stopAndAdd(() -> add(drive.localizer.getPose()))
                .strafeTo(new Vector2d(backFlower.x, backFlower.y - 10))
                .stopAndAdd(() -> add(drive.localizer.getPose()))
                .strafeTo(backFlower)
                .stopAndAdd(subsystems::stopIntake)
                .stopAndAdd(subsystems::alternateFlowerIntake)
                // move to right hive for april tag check
                .strafeToLinearHeading(rightHive, Math.toRadians(0))
                .build();

        Action secondCycle = drive.actionBuilder(new Pose2d(rightHive, Math.toRadians(0)))
                // when up, go to the other flower
                .strafeToLinearHeading(new Vector2d(leftFlower.x, -10), Math.toRadians(180))
                .strafeTo(leftFlower)
                // lower flower, start intake
                .stopAndAdd(subsystems::startIntake)
                .stopAndAdd(subsystems::alternateFlowerIntake) // now down
                .strafeTo(new Vector2d(leftFlower.x - 10, leftFlower.y))
                .strafeTo(leftFlower)
                // raise flower, stop intake
                .stopAndAdd(subsystems::stopIntake)
                .stopAndAdd(subsystems::alternateFlowerIntake) // now up
                .build();

        waitForStart();

        // shoot
        subsystems.startFlywheel();
        subsystems.shoot();

        Actions.runBlocking(firstCycle);

        // wait until hive is up
        while (true) {
            if (subsystems.getUp()) {
                subsystems.shoot();
                break;
            }
            sleep(50);
        }

        Actions.runBlocking(secondCycle);

        subsystems.stopAll();
    }
}
