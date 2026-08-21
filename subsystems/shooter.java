package org.firstinspires.ftc.teamcode.pedroPathing.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class shooter {

    private DcMotorEx shooterEsq;
    private DcMotorEx shooterDir;

    private static final double TICKS_PER_REV = 28.0;

    // Coeficientes do PIDF
    private double kP = 0.045;
    private double kI = 0.001;
    private double kD = 0.005;
    private double kF = 0.0032;

    private double targetRPM = 0.0;
    private double erroAnterior = 0.0;
    private double somaErro = 0.0;
    private ElapsedTime timer = new ElapsedTime();

    public void init(HardwareMap hardwareMap) {
        shooterEsq = hardwareMap.get(DcMotorEx.class, "shooterEsq");
        shooterDir = hardwareMap.get(DcMotorEx.class, "shooterDir");

        shooterEsq.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterDir.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterEsq.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterDir.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterEsq.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterDir.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        timer.reset();
    }

    // farante que o RPM recebido seja sempre positivo
    public void setTargetRPM(double rpm) {
        this.targetRPM = Math.abs(rpm);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getRPMAtual() {
        double velEsqTicks = shooterEsq.getVelocity();
        double velDirTicks = shooterDir.getVelocity();
        double mediaTicks = (Math.abs(velEsqTicks) + Math.abs(velDirTicks)) / 2.0;

        return (mediaTicks / TICKS_PER_REV) * 60.0;
    }

    public void update() {
        double dt = timer.seconds();
        timer.reset();

        if (dt <= 0 || dt > 0.1) dt = 0.02;

        if (targetRPM == 0) {
            shooterEsq.setPower(0);
            shooterDir.setPower(0);
            somaErro = 0;
            erroAnterior = 0;
            return;
        }

        double rpmAtual = getRPMAtual();
        double erro = targetRPM - rpmAtual;

        somaErro += erro * dt;
        somaErro = Math.max(-1000, Math.min(1000, somaErro));

        double derivativo = (erro - erroAnterior) / dt;
        erroAnterior = erro;

        double powerPID = (kP * erro) + (kI * somaErro) + (kD * derivativo);
        double powerFF = kF * targetRPM;

        double potenciaFinal = powerFF + powerPID;

        // liimita a potência entre 0.0 e 1.0 pra não travar o motor
        potenciaFinal = Math.max(0.0, Math.min(1.0, potenciaFinal));

        shooterEsq.setPower(potenciaFinal);
        shooterDir.setPower(potenciaFinal);
    }

    public boolean taNaVelocidadeIdeal() {
        return Math.abs(targetRPM - getRPMAtual()) < 50;
    }

    public void setCoeficientesPIDF(double p, double i, double d, double f) {
        this.kP = p;
        this.kI = i;
        this.kD = d;
        this.kF = f;
    }
}