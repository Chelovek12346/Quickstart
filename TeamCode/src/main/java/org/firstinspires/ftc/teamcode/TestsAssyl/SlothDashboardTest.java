package org.firstinspires.ftc.teamcode.TestsAssyl;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Commands;

@TeleOp(name = "Sloth + Dashboard Test")
public class SlothDashboardTest extends OpMode {
    private Commands commands;
    private FtcDashboard dashboard;
    private ElapsedTime timer;

    // Измени эту строку для проверки Sloth
    private String buildMarker = "Assyl was here";
    private String Testing = "RealRPM reaction on TargetRPM changing";

    private double signal;
    private double error;

    @Override
    public void init() {
        dashboard = FtcDashboard.getInstance();
        timer = new ElapsedTime();

        telemetry.addLine("Sloth + Dashboard test");
        telemetry.addData("Build", buildMarker);
        telemetry.addLine("Ready!");
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {

        double time = timer.seconds();

        // Данные для Dashboard
        TelemetryPacket packet = new TelemetryPacket();

        packet.put("MaxRPM", 3100);
        packet.put("MinRPM", 1000);
        packet.put("RealRPM", commands.realRPM);
        packet.put("TargetRPM", commands.targetRpm);

        dashboard.sendTelemetryPacket(packet);

        // Данные на Driver Station
        telemetry.addData("TEST:", Testing);
        telemetry.update();
    }

    @Override
    public void stop() {
        telemetry.addLine("Test stopped");
        telemetry.update();
    }

    //сделать нвоые графики реакции реалрпм
}
