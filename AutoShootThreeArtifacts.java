package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Autônomo: sai colado no gol azul -> anda pra trás -> vira e coleta 3 artefatos
 * -> vai até a linha de lançamento -> atira os 3 artefatos.
 *
 * IMPORTANTE: todas as Pose abaixo são PLACEHOLDERS (marcadas com "?").
 * Meça no mesmo sistema de coordenadas (polegadas) que vocês já usam no
 * Constants.java / Pinpoint e substitua pelos valores reais antes de rodar.
 * Heading em radianos, por isso o Math.toRadians(graus).
 */
@Autonomous(name = "Auto_3Artifact_Shoot")
public class AutoShootThreeArtifacts extends LinearOpMode {

    private Follower follower;
    private DcMotorEx shooter;
    private DcMotorEx intake;

    // ======================= POSES (MEDIR NO CAMPO) =======================
    // Robô encostado no gol azul, de frente pra ele
    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));

    // Depois de andar reto pra trás, sem girar (mesmo heading do startPose)
    private final Pose backPose = new Pose(0, 0, Math.toRadians(0));

    // Heading que o robô deve ter enquanto coleta (de frente pros artefatos)
    private final double collectHeading = Math.toRadians(0);

    // Os 3 artefatos, na ordem em que o caminho verde passa por cima deles
    private final Pose artifact1 = new Pose(0, 0, collectHeading);
    private final Pose artifact2 = new Pose(0, 0, collectHeading);
    private final Pose artifact3 = new Pose(0, 0, collectHeading);

    // Ponto na linha branca de lançamento, de frente pro gol azul
    private final Pose shootPose = new Pose(0, 0, Math.toRadians(0));
    // =======================================================================

    private PathChain backUp, turnAndCollect, driveToShoot;

    private enum State { BACK_UP, COLLECT, DRIVE_TO_SHOOT, SHOOT, DONE }
    private State state = State.BACK_UP;

    // controle simples do disparo (ajuste pros valores reais do seu ShooterTeleOp)
    private static final double SHOOTER_TARGET_VELOCITY = 1800; // ticks/s, ajuste
    private static final double VELOCITY_TOLERANCE = 50;
    private int shotsFired = 0;
    private long feederActionEndTime = 0;
    private boolean feederBusy = false;

    @Override
    public void runOpMode() {

        follower = new Follower(hardwareMap);
        follower.setStartingPose(startPose);

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        buildPaths();

        waitForStart();
        if (isStopRequested()) return;

        follower.followPath(backUp, true);
        state = State.BACK_UP;

        while (opModeIsActive() && state != State.DONE) {
            follower.update();

            switch (state) {

                case BACK_UP:
                    if (!follower.isBusy()) {
                        intake.setPower(1.0); // liga intake antes de entrar nos artefatos
                        follower.followPath(turnAndCollect, true);
                        state = State.COLLECT;
                    }
                    break;

                case COLLECT:
                    if (!follower.isBusy()) {
                        intake.setPower(0);
                        follower.followPath(driveToShoot, true);
                        state = State.DRIVE_TO_SHOOT;
                    }
                    break;

                case DRIVE_TO_SHOOT:
                    if (!follower.isBusy()) {
                        shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
                        shotsFired = 0;
                        state = State.SHOOT;
                    }
                    break;

                case SHOOT:
                    runShootSequence();
                    if (shotsFired >= 3) {
                        shooter.setPower(0);
                        state = State.DONE;
                    }
                    break;

                default:
                    break;
            }

            telemetry.addData("state", state);
            telemetry.addData("pose", follower.getPose());
            telemetry.addData("shooter vel", shooter.getVelocity());
            telemetry.update();
        }
    }

    private void buildPaths() {

        // Fase 1: reto pra trás, SEM girar (heading constante = mesmo de saída)
        backUp = follower.pathBuilder()
                .addPath(new BezierLine(new Point(startPose), new Point(backPose)))
                .setConstantHeadingInterpolation(startPose.getHeading())
                .build();

        // Fase 2: curva em S passando pelos 3 artefatos, girando ENQUANTO anda
        // (heading interpola do heading de saída até o heading de coleta)
        turnAndCollect = follower.pathBuilder()
                .addPath(new BezierCurve(
                        new Point(backPose),
                        new Point(artifact1),
                        new Point(artifact2),
                        new Point(artifact3)))
                .setLinearHeadingInterpolation(startPose.getHeading(), collectHeading)
                .build();

        // Fase 3: até a linha de lançamento, terminando de frente pro gol
        driveToShoot = follower.pathBuilder()
                .addPath(new BezierLine(new Point(artifact3), new Point(shootPose)))
                .setLinearHeadingInterpolation(collectHeading, shootPose.getHeading())
                .build();
    }

    /**
     * Dispara os 3 artefatos em sequência, um de cada vez, só quando o
     * flywheel está na velocidade alvo. Reaproveite aqui a mesma lógica de
     * gate de segurança do feeder que já existe no ShooterTeleOp.
     */
    private void runShootSequence() {
        boolean atSpeed = Math.abs(shooter.getVelocity() - SHOOTER_TARGET_VELOCITY) < VELOCITY_TOLERANCE;

        if (feederBusy) {
            if (System.currentTimeMillis() >= feederActionEndTime) {
                feederBusy = false;
                shotsFired++;
            }
            return;
        }

        if (atSpeed && shotsFired < 3) {
            // TODO: acionar o feeder/servo de disparo (mesmo comando do ShooterTeleOp)
            // feederServo.setPosition(FEED_POSITION);
            feederActionEndTime = System.currentTimeMillis() + 250; // duração do pulso, ajuste
            feederBusy = true;
        }
    }
}
