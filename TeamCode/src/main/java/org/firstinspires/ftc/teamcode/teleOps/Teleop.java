package org.firstinspires.ftc.teamcode.teleOps;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Commands;
import org.firstinspires.ftc.teamcode.Movement;
import org.firstinspires.ftc.teamcode.Storage;
import org.firstinspires.ftc.teamcode.TestsAssyl.DashboardTestConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Teleop")
public class Teleop extends OpMode {
    private FtcDashboard dashboard;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private Commands commands;
    private boolean flyWheelState, hoodState, rampState;
    public static double drivekP = 0.01, drivekI = 0.007, shootkP = 0.03, shootkI = 0.013, kD = 0.001, kF = 0.45, rotateSpeedDegPerSec = 220, drivePowerScale=1;

    private Movement movement;

    private double targetHeading = 0, headingTrimDeg, distanceTrimInches;

    private boolean shooting, flyWheelToggle;

    private ElapsedTime runtime;
    private double shootingTime = 0;

    private double gatePose, hoodPose, rampPose;

    double filterRPM = 0.0;
    final double alpha = 0.3;

    @Override
    public void init() {

        dashboard = FtcDashboard.getInstance();
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(Storage.autonomousEndPose);
        follower.update();

        movement = new Movement(
                hardwareMap,
                drivekP,
                drivekI,
                shootkP,
                shootkI,
                kD,
                kF,
                rotateSpeedDegPerSec,
                drivePowerScale,
                Math.toDegrees(follower.pose().heading())
        );

        runtime = new ElapsedTime();

        commands = new Commands(hardwareMap, telemetry);
        flyWheelToggle = true;
        hoodState = false;
        rampState = false;
        shooting = false;

        schedule(commands.closeGate);
        schedule(commands.raiseHood);
        schedule(commands.raiseRamp);
        schedule(commands.startFlyWheel);

        rampPose = 0.5;
        headingTrimDeg = 0;
        distanceTrimInches = 0;

        Scheduler.execute();
    }
    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe  = gamepad1.left_stick_x;
        double rotate  = -gamepad1.right_stick_x;

        if (Math.abs(forward) < 0.05) forward = 0;
        if (Math.abs(strafe)  < 0.05) strafe  = 0;
        if (Math.abs(rotate)  < 0.05) rotate  = 0;

        double heading = follower.pose().heading();
        double cos = Math.cos(-(heading + Math.PI / 2));
        double sin = Math.sin(-(heading + Math.PI / 2));
        double xField = strafe * cos - forward * sin;
        double yField = strafe * sin + forward * cos;

        commands.updateFlywheel();
        targetHeading = commands.updateCalculations(follower.pose(), distanceTrimInches);
        targetHeading += headingTrimDeg;

        movement.drive(
                xField,
                yField,
                gamepad1.right_stick_x,    // стик вправо
                -gamepad1.right_stick_y,   // стик вверх
                Math.toDegrees(heading),
                shooting,
                targetHeading,
                headingTrimDeg
        );

        follower.update();

        boolean isLeftHive = follower.pose().x() > 72;
        if (isLeftHive) {
            schedule(commands.aimLeftHive);
            gamepad1.setLedColor(1.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
            gamepad2.setLedColor(1.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
        } else {
            schedule(commands.aimRightHive);
            gamepad1.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
            gamepad2.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
        }

        if (gamepad1.rightTriggerWasPressed()) {
            shooting = true;
            schedule(commands.startIntake);
            schedule(commands.startTransfer);
        }

        if (shooting && Math.abs(movement.normalizeAngle(movement.normalizeAngle(Math.toDegrees(heading)) - targetHeading)) > 10) {
            shootingTime = runtime.milliseconds();
        }

        if (shooting && runtime.milliseconds() - shootingTime > 300) {
            schedule(commands.openGate);
        }

        if (gamepad1.rightTriggerWasReleased()) {
            shooting = false;
            schedule(commands.closeGate);
            schedule(commands.stopIntake);
            schedule(commands.stopTransfer);
        }

        if (gamepad1.rightStickButtonWasPressed()) {
            if (rampState) {
                schedule(commands.raiseRamp);
            } else {
                schedule(commands.lowerRamp);
            }
            rampState = !rampState;
        }

        if (gamepad1.leftTriggerWasPressed()) {
            schedule(commands.startIntake);
            schedule(commands.startTransfer);
        }

        if (gamepad1.leftTriggerWasReleased() || gamepad1.leftBumperWasReleased()) {
            schedule(commands.stopIntake);
            schedule(commands.stopTransfer);
        }

        if (gamepad1.leftBumperWasPressed()) {
            schedule(commands.reverseIntake);
            schedule(commands.reverseTransfer);
        }

        if (gamepad2.bWasPressed()) {
            headingTrimDeg -= 1;
        }
        if (gamepad2.xWasPressed()) {
            headingTrimDeg += 1;
        }
        if (gamepad2.dpadUpWasPressed()) {
            commands.yCorrection -= 1;
        }
        if (gamepad2.dpadDownWasPressed()) {
            commands.yCorrection += 1;
        }
        if (gamepad2.dpadRightWasPressed()) {
            commands.xCorrection += 1;
        }
        if (gamepad2.dpadLeftWasPressed()) {
            commands.xCorrection -= 1;
        }
        if (gamepad1.dpadLeftWasPressed()){
            follower.setPose(poseFactory.of(8, 136.72, targetHeading));
        }

//        if (gamepad1.dpadUpWasPressed()) {
//            commands.targetRpm += 50;
//        }
//
//        if (gamepad1.dpadDownWasPressed()) {
//            commands.targetRpm -= 50;
//        }
//
//        if (gamepad1.dpadLeftWasPressed()) {
//            commands.targetRpm -= 10;
//        }
//
//        if (gamepad1.dpadRightWasPressed()) {
//            commands.targetRpm += 10;
//        }

        Scheduler.execute();

        telemetry.addData("Target Heading:", targetHeading);
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", commands.normalizeAngle(Math.toDegrees(heading)));
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("MaxRPM", 2550);
        packet.put("MinRPM", 2350);
        packet.put("RealRPM", commands.realRPM);
        packet.put("TargetRPM", commands.targetRpm);

        dashboard.sendTelemetryPacket(packet);
        //3, 5, 7,9 , 11 ,13 - сделать подбор kV, kS (есче к данияру)
    }
}