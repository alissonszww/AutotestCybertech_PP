package org.firstinspires.ftc.teamcode.pedroPathing.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
@TeleOp(name = "Teste Trava 2x CRServo", group = "TeleOp Testes")
public class teste_travazero extends OpMode {

    // HARDWARE (Dois Servos Continuos)
    private CRServo latchEsq;
    private CRServo latchDir;

    // CONFIGURAÇÃO DE POTÊNCIA
    private static final double POWER_ABRIR = 0.7;
    private static final double POWER_FECHAR = -0.7;
    private static final double POWER_PARADO = 0.0;

    // TEMPO DE MOVIMENTO (em milissegundos)
    private static final double TEMPO_MOVIMENTO_MS = 1000.0;

    private enum EstadoLatch {
        FECHADO,
        ABRINDO,
        ABERTO,
        FECHANDO
    }

    private EstadoLatch estado = EstadoLatch.FECHADO;
    private boolean xPressionadoAnterior = false;
    private ElapsedTime cronometro = new ElapsedTime();

    @Override
    public void init() {
        // Mapeia os dois servos no Control Hub
        latchEsq = hardwareMap.get(CRServo.class, "latchEsq");
        latchDir = hardwareMap.get(CRServo.class, "latchDir");

        // Inverte um dos lados para trabalharem juntos
        latchEsq.setDirection(DcMotorSimple.Direction.FORWARD);
        latchDir.setDirection(DcMotorSimple.Direction.REVERSE);

        pararServos();

        telemetry.addData("Status", "Servos Inicializados e Parados");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Permite testar tanto pelo Gamepad 1 quanto pelo Gamepad 2
        boolean xPressionadoAgora = gamepad1.x || gamepad2.x;
        boolean xAcabouDeSerPressionado = xPressionadoAgora && !xPressionadoAnterior;

        if (xAcabouDeSerPressionado) {
            if (estado == EstadoLatch.FECHADO) {
                estado = EstadoLatch.ABRINDO;
                cronometro.reset();
            } else if (estado == EstadoLatch.ABERTO) {
                estado = EstadoLatch.FECHANDO;
                cronometro.reset();
            }
        }

        atualizarLatch();
        xPressionadoAnterior = xPressionadoAgora;

        telemetry.addData("Estado Atual", estado);
        telemetry.addData("Tempo Decorrido (ms)", cronometro.milliseconds());
        telemetry.update();
    }

    private void atualizarLatch() {
        switch (estado) {
            case ABRINDO:
                definirPotencia(POWER_ABRIR);
                if (cronometro.milliseconds() >= TEMPO_MOVIMENTO_MS) {
                    pararServos();
                    estado = EstadoLatch.ABERTO;
                }
                break;

            case FECHANDO:
                definirPotencia(POWER_FECHAR);
                if (cronometro.milliseconds() >= TEMPO_MOVIMENTO_MS) {
                    pararServos();
                    estado = EstadoLatch.FECHADO;
                }
                break;

            case FECHADO:
            case ABERTO:
                pararServos();
                break;
        }
    }

    private void definirPotencia(double potencia) {
        latchEsq.setPower(potencia);
        latchDir.setPower(potencia);
    }

    private void pararServos() {
        latchEsq.setPower(POWER_PARADO);
        latchDir.setPower(POWER_PARADO);
    }
}