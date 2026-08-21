package org.firstinspires.ftc.teamcode.pedroPathing.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LimelightSubsystem {

    private Limelight3A limelight;

    // Constante de ganho pra mira. Se ficar preguiçoso aumenta, se tremer diminui.
    private double Kp = 0.03;

    // 💡 ID da AprilTag que queremos mirar exclusivamente (20 = Gol Azul)
    private final int ALVO_ID = 20;

    // Configura e liga a Limelight
    public void init(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    // Método interno que procura especificamente a Tag 20 na tela
    private LLResultTypes.FiducialResult getTagDesejada() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            // Passa por todas as tags que a Limelight está enxergando no momento
            for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                if (fiducial.getFiducialId() == ALVO_ID) {
                    return fiducial; // Achou a tag 20! Retorna os dados dela
                }
            }
        }
        return null; // Não está enxergando a tag 20
    }

    // Retorna true APENAS se estiver enxergando a AprilTag 20
    public boolean temAlvo() {
        return getTagDesejada() != null;
    }

    // Pega os graus de desalinhamento horizontal (tx) apenas da Tag 20
    public double getTx() {
        LLResultTypes.FiducialResult tag = getTagDesejada();
        if (tag != null) {
            return tag.getTargetXDegrees(); // Retorna o TX exclusivo dessa Tag
        }
        return 0.0;
    }

    // Calcula a força ideal pro motor360 centralizar no alvo
    public double calcularForcaAlinhamento() {
        if (!temAlvo()) {
            return 0.0; // Sem alvo ID 20 = motor parado
        }

        double tx = getTx();

        // ZONA MORTA: Se a margem de erro for menor que 1.0 grau, considera alinhado
        if (Math.abs(tx) < 1.0) {
            return 0.0;
        }

        double power = tx * Kp;

        // POTÊNCIA MÍNIMA: Vence o atrito estático do motor para pequenos ajustes
        double minPower = 0.08;
        if (Math.abs(power) < minPower) {
            power = Math.signum(power) * minPower;
        }

        // Limita a velocidade maxima em 50% pra nao girar bruscamente
        return Math.max(-0.5, Math.min(0.5, power));
    }

    // Método utilitário para saber se a turreta está no ponto exato de disparo
    public boolean estaAlinhado() {
        return temAlvo() && Math.abs(getTx()) < 1.0;
    }

    // Permite ajustar o Kp de fora se precisar
    public void setKp(double novoKp) {
        this.Kp = novoKp;
    }

    // Desliga a câmera ao encerrar
    public void desligar() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}