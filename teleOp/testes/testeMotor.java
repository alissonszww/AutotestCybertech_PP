package org.firstinspires.ftc.teamcode.pedroPathing.teleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@Disabled
@TeleOp (name = "Teste Servo", group =
        "Tests")
public class testeMotor extends
        LinearOpMode {

    private CRServo intake;

    private int intakeState = 0; // 0 = desligado, 1 = horário, -1 = anti-horário

    private boolean lastRB = false;
    private boolean lastRT = false;

    @Override
    public void runOpMode() throws InterruptedException {

        intake    = hardwareMap.get(CRServo.class, "latch");

        telemetry.addLine("Pronto para o Start!");
        telemetry.update();

        waitForStart();

        // --- 3. LOOP PRINCIPAL DO TELEOP ---
        while (opModeIsActive() && !isStopRequested()) {



            // TOGGLE DO INTAKE
            // RB = horário
            // RT = anti-horário
            // ==========================

// Detecta clique do RB
            if (gamepad2.right_bumper && !lastRB) {

                if (intakeState == -1) {
                    intakeState = 0; // desliga
                } else {
                    intakeState = -1; // liga horário
                }
            }

// Detecta clique do RT
            if (gamepad2.right_trigger > 0.5 && !lastRT) {

                if (intakeState == 1) {
                    intakeState = 0; // desliga
                } else {
                    intakeState = 1; // liga anti-horário
                }
            }

// Salva estado dos botões
            lastRB = gamepad2.right_bumper;
            lastRT = gamepad2.right_trigger > 0.5;

// Aplica potência
            switch (intakeState) {

                case 1: // horário
                    intake.setPower(1.0);
                    break;

                case -1: // anti-horário+
                    intake.setPower(-1.0);
                    break;

                default: // desligado
                    intake.setPower(0.0);
                    break;
            }




            telemetry.addData("Intake Power", intake.getPower());
            telemetry.update();
        }
    }
}