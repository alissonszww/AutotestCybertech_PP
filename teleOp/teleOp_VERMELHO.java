package org.firstinspires.ftc.teamcode.pedroPathing.teleOp;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.subsystems.travaShooter;
import org.firstinspires.ftc.teamcode.pedroPathing.subsystems.shooter;
import org.firstinspires.ftc.teamcode.pedroPathing.subsystems.shooter360v2;

@TeleOp(name = "TeleOp VERMELHO", group = "teleOp")
public class teleOp_VERMELHO extends LinearOpMode {

    // --- CHASSI (gerenciado pelo PedroPathing)
    private Follower follower;

    // --- MECANISMOS
    private shooter shooter = new shooter();
    private shooter360v2 torreta360 = new shooter360v2();
    private travaShooter trava = new travaShooter();

    private DcMotorEx intake;
    private DcMotorEx shooterEsq;
    private DcMotorEx shooterDir;
    private DcMotorEx motor360;

    // CONFIGURAÇÃO DE ESTADOS
    private double shooterVelocidade = 0.0;
    private int intakeState = 0;
    private boolean autoAimAtivado = false;

    // gamepads (Edge Detection)
    private Gamepad currG1 = new Gamepad();
    private Gamepad prevG1 = new Gamepad();
    private Gamepad currG2 = new Gamepad();
    private Gamepad prevG2 = new Gamepad();

    @Override
    public void runOpMode() throws InterruptedException {

        // Inicializa o Follower do PedroPathing usando a sua classe Constants
        follower = Constants.createFollower(hardwareMap);

        inicializarHardware();
        trava.init(hardwareMap);
        shooter.init(hardwareMap);
        torreta360.init(hardwareMap);

        torreta360.setTargetTagID(20);

        telemetry.addLine("Hardware, Torreta 360 e PedroPathing configurados.");
        telemetry.addData("ID Alvo Configurado", torreta360.getTargetTagID());
        telemetry.addLine("Pronto para o Start!");
        telemetry.update();

        follower.startTeleopDrive();

        waitForStart();

        // --- LOOP PRINCIPAL DO TELEOP
        while (opModeIsActive() && !isStopRequested()) {

            atualizarControles();

            controlarChassi();
            controlarShooter();
            controlarLatch();
            controlarRotacaoShooter();
            controlarIntake();

            trava.update(); // Atualiza a contagem de tempo da trava em background

            exibirTelemetria();
        }
    }

    // CONTROLES E LÓGICA

    private void atualizarControles() {
        prevG1.copy(currG1);
        currG1.copy(gamepad1);

        prevG2.copy(currG2);
        currG2.copy(gamepad2);
    }

    private void controlarChassi() {
        double y  = -currG1.left_stick_y;
        double x  = currG1.left_stick_x;
        double rx = currG1.right_stick_x;

        follower.setTeleOpDrive(y, -x, -rx);
        follower.update();
    }

    private void controlarShooter() {
        if (currG2.a && !prevG2.a) {
            if (shooter.getTargetRPM() == 6000) {
                shooter.setTargetRPM(0);
            } else {
                shooter.setTargetRPM(6000);
            }
        }

        if (currG2.b && !prevG2.b) {
            if (shooter.getTargetRPM() == 3500) {
                shooter.setTargetRPM(0);
            } else {
                shooter.setTargetRPM(3500);
            }
        }

        shooter.update();
    }

    private void controlarLatch() {
        // Dispara o ciclo automático da trava ao apertar o botão X no Gamepad 2
        if (currG2.x && !prevG2.x) {
            trava.acionar();
        }
    }

    private void controlarRotacaoShooter() {
        if (currG2.y && !prevG2.y) {
            autoAimAtivado = !autoAimAtivado;
            if (autoAimAtivado) {
                torreta360.resetTimer();
            }
        }

        if (autoAimAtivado) {
            torreta360.update();
        } else {
            double powerRotacao = currG2.left_stick_x * 0.5;
            motor360.setPower(powerRotacao);
        }
    }

    private void controlarIntake() {
        if (currG2.right_trigger > 0.5 && !(prevG2.right_trigger > 0.5)) {
            intakeState = (intakeState == 1) ? 0 : 1;
        }

        if (currG2.right_bumper && !prevG2.right_bumper) {
            intakeState = (intakeState == -1) ? 0 : -1;
        }

        if (currG2.left_bumper && !prevG2.left_bumper) {
            intakeState = (intakeState == -2) ? 0 : -2;
        }

        if (currG2.left_trigger > 0.5 && !(prevG2.left_trigger > 0.5)) {
            intakeState = (intakeState == 2) ? 0 : 2;
        }

        switch (intakeState) {
            case 1:
                intake.setPower(1.0);
                break;
            case -1:
                intake.setPower(-1.0);
                break;
            case 2:
                intake.setPower(0.5);
                break;
            case -2:
                intake.setPower(-0.3);
                break;
            default:
                intake.setPower(0.0);
                break;
        }
    }

    private void inicializarHardware() {
        intake     = hardwareMap.get(DcMotorEx.class, "intake");
        shooterEsq = hardwareMap.get(DcMotorEx.class, "shooterEsq");
        shooterDir = hardwareMap.get(DcMotorEx.class, "shooterDir");
        motor360   = hardwareMap.get(DcMotorEx.class, "motor360");

        shooterDir.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterEsq.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterEsq.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterDir.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        motor360.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void exibirTelemetria() {
        telemetry.addLine("--- STATUS DO CHASSI (PedroPathing) ---");
        telemetry.addData("X (Odometria)", "%.1f", follower.getPose().getX());
        telemetry.addData("Y (Odometria)", "%.1f", follower.getPose().getY());
        telemetry.addData("Ângulo", "%.1f°", Math.toDegrees(follower.getPose().getHeading()));

        telemetry.addLine("\n--- MIRA AUTOMÁTICA (TORRETA 360) ---");
        if (autoAimAtivado) {
            telemetry.addData("Modo", "🟢 AUTO-AIM ATIVADO");
            telemetry.addData("Alvo", torreta360.isTargetLocked() ? "TRAVADO" : "PROCURANDO...");
            telemetry.addData("Erro Atual (Tx)", "%.2f°", torreta360.getUltimoErro());
        } else {
            telemetry.addData("Modo", "🔴 MANUAL");
        }

        telemetry.addLine("\n--- STATUS DOS MECANISMOS ---");

        String textoIntake = "Desligado";
        if (intakeState == 1) textoIntake = "Máximo (1.0) [RT]";
        else if (intakeState == -1) textoIntake = "Rev. Máximo (-1.0) [RB]";
        else if (intakeState == 2) textoIntake = "Lento (0.5) [LB]";
        else if (intakeState == -2) textoIntake = "Rev. Lento (-0.3) [LT]";

        telemetry.addData("Intake", textoIntake);
        telemetry.addData("Shooter Alvo (RPM)", shooter.getTargetRPM());
        telemetry.addData("Shooter Esq/Dir", "%.0f / %.0f", shooterEsq.getVelocity(), shooterDir.getVelocity());
        telemetry.addData("Trava (Latch)", "Pressione X no G2 para acionar");

        telemetry.update();
    }
}