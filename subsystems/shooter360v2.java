package org.firstinspires.ftc.teamcode.pedroPathing.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes; // Importante para acessar FiducialResult
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/**
 * torreta de 360 graus autalizada pra buscar e alinhar com AprilTags no opmode.
 */
public class shooter360v2 {

    private DcMotorEx torreta;
    private Limelight3A limelight;

    private double kp = 0.02;
    private double kd = 0.005;

    // ID do alvo rastreado (use -1 para rastrear qualquer Tag)
    private int targetTagID = -1;

    // Alvo é sempre o centro da tela (0 graus)
    private final double goalx = 0;

    private double ultimoErro = 0;
    private double tolerancia = 0.5;
    private boolean targetLocked = false; // flag para monitoramento

    private final double MAX_POWER = 0.6;
    private double power = 0;

    private final ElapsedTime timer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        torreta = hwMap.get(DcMotorEx.class, "motor360");
        torreta.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        torreta.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        torreta.setDirection(DcMotorSimple.Direction.REVERSE);

        limelight = hwMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        timer.reset();
    }

    /**
     * Define o ID da AprilTag que a torreta deve rastrear
     * @param targetTagID ID da Tag (ex: 20, 21, 22...). -1 pra aceitar qualquer Tag detectada.
     */
    public void setTargetTagID(int targetTagID) {
        this.targetTagID = targetTagID;
    }

    public int getTargetTagID() {
        return targetTagID;
    }

    /**
     * Lógica central: filtra pelo ID configurado e ajusta a torreta.
     */
    public void update() {
        double deltaTempo = timer.seconds();
        timer.reset();

        LLResult result = limelight.getLatestResult();

        // Se não houver resultado válido, para a torreta
        if (result == null || !result.isValid()) {
            torreta.setPower(0);
            ultimoErro = 0;
            targetLocked = false;
            return;
        }

        // --- FILTRAGEM DO ID CONFIGURADO ---
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        double tx = 0;
        boolean found = false;

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            // verifica se bate com o ID especificado ou se está em modo genérico (-1)
            if (targetTagID == -1 || fiducial.getFiducialId() == targetTagID) {
                tx = fiducial.getTargetXDegrees();
                found = true;
                break; // Encontrou o alvo desejado, encerra a busca
            }
        }

        // Se não encontrar a Tag especificada, zera os motores e status
        if (!found) {
            torreta.setPower(0);
            ultimoErro = 0;
            targetLocked = false;
            return;
        }

        targetLocked = true;

        // --- CÁLCULO DO CONTROLE ---
        double erro = goalx - tx;
        double pTermo = erro * kp;
        double dTermo = 0;

        if (deltaTempo > 0) {
            dTermo = ((erro - ultimoErro) / deltaTempo) * kd;
        }

        if (Math.abs(erro) < tolerancia) {
            power = 0;
        } else {
            power = Range.clip(pTermo + dTermo, -MAX_POWER, MAX_POWER);
        }

        torreta.setPower(power);
        ultimoErro = erro;
    }

    public boolean isTargetLocked() {
        return targetLocked;
    }

    public double getUltimoErro() {
        return ultimoErro;
    }

    public double getPower() {
        return power;
    }

    // MÉTODOS AUXILIARES

    public void resetTimer() {
        timer.reset();
    }

    public void setKp(double newKp) {
        kp = newKp;
    }

    public double getKp() {
        return kp;
    }

    public void setKd(double newKd) {
        kd = newKd;
    }

    public void setTolerancia(double graus) {
        tolerancia = graus;
    }
}