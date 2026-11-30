package org.firstinspires.ftc.teamcode.TestsAssyl;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Sloth + Dashboard Test")
public class SlothDashboardTest extends OpMode {
    private FtcDashboard dashboard;
    private ElapsedTime timer;

    // Измени эту строку для проверки Sloth
    private String buildMarker = "BUILD dhjbhjbsdf";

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

        // Генерация сигнала
        signal = DashboardTestConfig.amplitude *
                Math.sin(2 * Math.PI *
                        DashboardTestConfig.frequency * time)
                + DashboardTestConfig.offset;

        // Ошибка относительно целевого значения
        error = DashboardTestConfig.target - signal;

        // Данные для Dashboard
        TelemetryPacket packet = new TelemetryPacket();

        packet.put("Signal", signal);
        packet.put("Target", DashboardTestConfig.target);
        packet.put("Error", error);
        packet.put("Amplitude", DashboardTestConfig.amplitude);
        packet.put("Frequency", DashboardTestConfig.frequency);

        dashboard.sendTelemetryPacket(packet);

        // Данные на Driver Station
        telemetry.addData("Build", buildMarker);
        telemetry.addData("Time", "%.2f", time);
        telemetry.addData("Signal", "%.3f", signal);
        telemetry.addData("Target", "%.3f",
                DashboardTestConfig.target);
        telemetry.addData("Error", "%.3f", error);
        telemetry.update();
    }

    @Override
    public void stop() {
        telemetry.addLine("Test stopped");
        telemetry.update();
    }
}
