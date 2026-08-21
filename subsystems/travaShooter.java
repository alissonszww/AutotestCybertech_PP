package org.firstinspires.ftc.teamcode.pedroPathing.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class travaShooter {
    private CRServo latchEsq;
    private CRServo latchDir;
    private ElapsedTime timer = new ElapsedTime();

    private boolean isMoving = false;
    private boolean estaAberto = false; // Armazena se a trava está aberta ou fechada
    private double duracaoMovimento = 0.5; // Tempo em segundos para a rotação

    private static final double POWER_TRAVAR = 0.7;
    private static final double POWER_DESTRAVAR = -1.0;

    public void init(HardwareMap hardwareMap) {
        latchEsq = hardwareMap.get(CRServo.class, "latchEsq");
        latchDir = hardwareMap.get(CRServo.class, "latchDir");

        latchEsq.setDirection(DcMotorSimple.Direction.FORWARD);
        latchDir.setDirection(DcMotorSimple.Direction.REVERSE);
        parar();
    }

    // Mantém o motor rodando até dar o tempo limite e depois desliga
    public void update() {
        if (isMoving && timer.seconds() >= duracaoMovimento) {
            parar();
            isMoving = false;
        }
    }

    // Alterna o estado a cada chamada
    public void acionar() {
        // Ignora novos cliques enquanto o servo já estiver se movimentando
        if (isMoving) return;

        if (estaAberto) {
            // Se estava aberto, gira para fechar/travar
            latchEsq.setPower(POWER_TRAVAR);
            latchDir.setPower(POWER_TRAVAR);
        } else {
            // Se estava fechado, gira para abrir/destravar
            latchEsq.setPower(POWER_DESTRAVAR);
            latchDir.setPower(POWER_DESTRAVAR);
            estaAberto = true;
        }

        timer.reset();
        isMoving = true;
    }

    public void parar() {
        latchEsq.setPower(0.0);
        latchDir.setPower(0.0);
    }

    public boolean isEstaAberto() {
        return estaAberto;
    }
}