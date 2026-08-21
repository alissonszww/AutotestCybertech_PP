package org.firstinspires.ftc.teamcode.pedroPathing.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.subsystems.shooter;
import org.firstinspires.ftc.teamcode.pedroPathing.subsystems.shooter360v2;
import org.firstinspires.ftc.teamcode.pedroPathing.subsystems.travaShooter;

@Autonomous(name = "Auto Vermelho Longe", group = "AutonomoVermelhoCicloDuplo")
public class AutonomoVermelhoCicloDuplo extends OpMode {

    private Follower follower;
    private Timer pathTimer, opmodeTimer;

    // --- SUBSISTEMAS INTEGRADOS ---
    private shooter shooterSub = new shooter();
    private shooter360v2 torreta360 = new shooter360v2();

    private DcMotorEx intake;

    private static final double TEMPO_TOTAL_AUTONOMO = 30.0;
    private static final double MARGEM_PARA_PARK = 2.0;

    public enum PathState {
        DRIVE_TO_SHOOT,
        WAITING_FOR_SHOOT_POS,
        AIM_AND_SHOOT_PRELOAD,
        TURN_TO_ARTIFACTS,
        WAITING_TURN_TO_ARTIFACTS,
        DRIVE_TO_ARTIFACTS,
        WAITING_DRIVE_TO_ARTIFACTS,
        PUSH_ARTIFACTS_TO_WALL,
        WAITING_PUSH_TO_WALL,
        RETURN_TO_SHOOT,
        WAITING_RETURN_TO_SHOOT,
        AIM_AND_SHOOT_SECOND_BATCH,
        // ===== NOVO: terceiro ciclo (trajetória laranja na imagem) =====
        TURN_TO_ARTIFACTS_2,
        WAITING_TURN_TO_ARTIFACTS_2,
        DRIVE_TO_ARTIFACTS_2,
        WAITING_DRIVE_TO_ARTIFACTS_2,
        PUSH_ARTIFACTS_TO_WALL_2,
        WAITING_PUSH_TO_WALL_2,
        RETURN_TO_SHOOT_2,
        WAITING_RETURN_TO_SHOOT_2,
        AIM_AND_SHOOT_THIRD_BATCH,
        // ================================================================
        DRIVE_TO_PARK,
        WAITING_DRIVE_TO_PARK,
        FINISHED
    }

    PathState pathState;

    private final Pose startPose        = new Pose(45.00, 8.00, Math.toRadians(90));
    private final Pose shootPose        = new Pose(68.54, 17.25, Math.toRadians(120));
    private final Pose turnToArtifacts  = new Pose(68.54, 41.68, Math.toRadians(180));
    private final Pose artifactsPose    = new Pose(52.30, 41.68, Math.toRadians(180));
    private final Pose wallPushPose     = new Pose(18.31, 40.68, Math.toRadians(180));
    private final Pose returnShootPose  = new Pose(68.54, 17.25, Math.toRadians(120));
    private final Pose parkPose         = new Pose(30.00, 30.00, Math.toRadians(90));
    private final Pose turnToArtifacts2 = new Pose(0.0, 0.0, Math.toRadians(180)); // gira para encarar o 3º trio de artefatos
    private final Pose artifactsPose2   = new Pose(0.0, 0.0, Math.toRadians(180)); // posição junto ao 3º trio de artefatos
    private final Pose wallPushPose2    = new Pose(0.0, 0.0, Math.toRadians(180)); // empurra o 3º trio contra a parede

    // ================== PATHS ==================
    private PathChain driveToShootPath;
    private PathChain turnToArtifactsPath;
    private PathChain driveToArtifactsPath;
    private PathChain pushToWallPath;
    private PathChain returnToShootPath;
    private PathChain driveToParkPath;

    // NOVO: caminhos do terceiro ciclo
    private PathChain turnToArtifactsPath2;
    private PathChain driveToArtifactsPath2;
    private PathChain pushToWallPath2;
    private PathChain returnToShootPath2;

    public void buildPaths() {
        driveToShootPath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPose.getHeading())
                .build();

        turnToArtifactsPath = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, turnToArtifacts))
                .setLinearHeadingInterpolation(shootPose.getHeading(), turnToArtifacts.getHeading())
                .build();

        driveToArtifactsPath = follower.pathBuilder()
                .addPath(new BezierLine(turnToArtifacts, artifactsPose))
                .setLinearHeadingInterpolation(turnToArtifacts.getHeading(), artifactsPose.getHeading())
                .build();

        pushToWallPath = follower.pathBuilder()
                .addPath(new BezierLine(artifactsPose, wallPushPose))
                .setLinearHeadingInterpolation(artifactsPose.getHeading(), wallPushPose.getHeading())
                .build();

        returnToShootPath = follower.pathBuilder()
                .addPath(new BezierLine(wallPushPose, returnShootPose))
                .setLinearHeadingInterpolation(wallPushPose.getHeading(), returnShootPose.getHeading())
                .build();

        driveToParkPath = follower.pathBuilder()
                .addPath(new BezierLine(returnShootPose, parkPose))
                .setLinearHeadingInterpolation(returnShootPose.getHeading(), parkPose.getHeading())
                .build();

        // ===== NOVO: caminhos do terceiro ciclo =====
        turnToArtifactsPath2 = follower.pathBuilder()
                .addPath(new BezierLine(returnShootPose, turnToArtifacts2))
                .setLinearHeadingInterpolation(returnShootPose.getHeading(), turnToArtifacts2.getHeading())
                .build();

        driveToArtifactsPath2 = follower.pathBuilder()
                .addPath(new BezierLine(turnToArtifacts2, artifactsPose2))
                .setLinearHeadingInterpolation(turnToArtifacts2.getHeading(), artifactsPose2.getHeading())
                .build();

        pushToWallPath2 = follower.pathBuilder()
                .addPath(new BezierLine(artifactsPose2, wallPushPose2))
                .setLinearHeadingInterpolation(artifactsPose2.getHeading(), wallPushPose2.getHeading())
                .build();

        returnToShootPath2 = follower.pathBuilder()
                .addPath(new BezierLine(wallPushPose2, returnShootPose))
                .setLinearHeadingInterpolation(wallPushPose2.getHeading(), returnShootPose.getHeading())
                .build();
        // ================================================
    }

    public void statePathUpdate() {

        // --- SISTEMA DE SEGURANÇA (OVERRIDE PARA ESTACIONAR) ---
        if (opmodeTimer.getElapsedTimeSeconds() > (TEMPO_TOTAL_AUTONOMO - MARGEM_PARA_PARK)
                && pathState != PathState.DRIVE_TO_PARK
                && pathState != PathState.WAITING_DRIVE_TO_PARK
                && pathState != PathState.FINISHED) {

            // Desliga todos os mecanismos imediatamente antes de correr para o park
            intake.setPower(0);
            shooterSub.setTargetRPM(0);
            setPathState(PathState.DRIVE_TO_PARK);
        }

        switch (pathState) {

            case DRIVE_TO_SHOOT:
                follower.followPath(driveToShootPath, true);
                shooterSub.setTargetRPM(6000); // Já liga o RPM no caminho
                setPathState(PathState.WAITING_FOR_SHOOT_POS);
                break;

            case WAITING_FOR_SHOOT_POS:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 3.5) {
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT_PRELOAD);
                }
                break;

            case AIM_AND_SHOOT_PRELOAD:
                torreta360.update(); // Limelight calculando e girando a torreta

                double tempoPreload = pathTimer.getElapsedTimeSeconds();

                if (tempoPreload < 1.0) {
                    // 1 segundo para mirar perfeitamente e o RPM estabilizar
                    // O intake fica parado para não disparar antes da hora
                    intake.setPower(0.0);
                } else if (tempoPreload >= 1.0 && tempoPreload < 2.5) {
                    // Liga o intake para empurrar o artefato para dentro do shooter
                    intake.setPower(-1.0);
                } else {
                    // Finaliza o disparo e avança
                    intake.setPower(0.0);
                    setPathState(PathState.TURN_TO_ARTIFACTS);
                }
                break;

            case TURN_TO_ARTIFACTS:
                follower.followPath(turnToArtifactsPath, true);
                setPathState(PathState.WAITING_TURN_TO_ARTIFACTS);
                break;

            case WAITING_TURN_TO_ARTIFACTS:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.0) {
                    setPathState(PathState.DRIVE_TO_ARTIFACTS);
                }
                break;

            case DRIVE_TO_ARTIFACTS:
                follower.followPath(driveToArtifactsPath, true);
                intake.setPower(-0.5); // Liga intake para sugar os artefatos
                setPathState(PathState.WAITING_DRIVE_TO_ARTIFACTS);
                break;

            case WAITING_DRIVE_TO_ARTIFACTS:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.0) {
                    setPathState(PathState.PUSH_ARTIFACTS_TO_WALL);
                }
                break;

            case PUSH_ARTIFACTS_TO_WALL:
                follower.followPath(pushToWallPath, true);
                intake.setPower(-0.5); // Mantém sugando
                setPathState(PathState.WAITING_PUSH_TO_WALL);
                break;

            case WAITING_PUSH_TO_WALL:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 2.0) {
                    setPathState(PathState.RETURN_TO_SHOOT);
                }
                break;

            case RETURN_TO_SHOOT:
                follower.followPath(returnToShootPath, true);
                intake.setPower(-0.25); // Mantém sugando enquanto volta
                setPathState(PathState.WAITING_RETURN_TO_SHOOT);
                break;

            case WAITING_RETURN_TO_SHOOT:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 3.0) {
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT_SECOND_BATCH);
                }
                break;

            case AIM_AND_SHOOT_SECOND_BATCH:
                torreta360.update();

                double tempoBatch = pathTimer.getElapsedTimeSeconds();

                if (tempoBatch < 1.0) {
                    // Pausa o intake momentaneamente para a torreta travar o alvo
                    intake.setPower(0.0);
                } else if (tempoBatch >= 1.0 && tempoBatch < 4.0) {
                    // Liga o intake de novo por 3s para despejar tudo o que pegou na parede
                    intake.setPower(-1.0);
                } else {
                    intake.setPower(0.0);
                    // NOVO: em vez de ir direto pro park, busca o 3º trio de artefatos
                    setPathState(PathState.TURN_TO_ARTIFACTS_2);
                }
                break;

            // ===== NOVO: terceiro ciclo (busca o 3º trio, empurra na parede e atira) =====
            case TURN_TO_ARTIFACTS_2:
                follower.followPath(turnToArtifactsPath2, true);
                setPathState(PathState.WAITING_TURN_TO_ARTIFACTS_2);
                break;

            case WAITING_TURN_TO_ARTIFACTS_2:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.0) {
                    setPathState(PathState.DRIVE_TO_ARTIFACTS_2);
                }
                break;

            case DRIVE_TO_ARTIFACTS_2:
                follower.followPath(driveToArtifactsPath2, true);
                intake.setPower(-0.5); // Liga intake para sugar o 3º trio
                setPathState(PathState.WAITING_DRIVE_TO_ARTIFACTS_2);
                break;

            case WAITING_DRIVE_TO_ARTIFACTS_2:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.0) {
                    setPathState(PathState.PUSH_ARTIFACTS_TO_WALL_2);
                }
                break;

            case PUSH_ARTIFACTS_TO_WALL_2:
                follower.followPath(pushToWallPath2, true);
                intake.setPower(-0.5); // Mantém sugando
                setPathState(PathState.WAITING_PUSH_TO_WALL_2);
                break;

            case WAITING_PUSH_TO_WALL_2:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 2.0) {
                    // Desengasgue: breve inversão em potência baixa logo após empurrar/coletar
                    intake.setPower(-0.4);
                    setPathState(PathState.RETURN_TO_SHOOT_2);
                }
                break;

            case RETURN_TO_SHOOT_2:
                follower.followPath(returnToShootPath2, true);
                // Desengasgue: depois de 0.5s voltando, puxa de volta pra frente
                if (pathTimer.getElapsedTimeSeconds() > 0.5) {
                    intake.setPower(0.4);
                }
                setPathState(PathState.WAITING_RETURN_TO_SHOOT_2);
                break;

            case WAITING_RETURN_TO_SHOOT_2:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 3.0) {
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT_THIRD_BATCH);
                }
                break;

            case AIM_AND_SHOOT_THIRD_BATCH:
                torreta360.update();

                double tempoBatch2 = pathTimer.getElapsedTimeSeconds();

                // Desengasgue: pulso de reversão curto antes de alimentar o shooter
                if (tempoBatch2 < 0.5) {
                    intake.setPower(0.5); // empurra rapidamente para destravar os artefatos
                } else if (tempoBatch2 >= 0.5 && tempoBatch2 < 1.0) {
                    intake.setPower(0.0); // aguarda estabilização da mira e do RPM
                } else if (tempoBatch2 >= 1.0 && tempoBatch2 < 5.0) {
                    intake.setPower(-1.0); // puxa de volta e alimenta o shooter (dispara)
                } else {
                    intake.setPower(0.0);
                    shooterSub.setTargetRPM(0); // Desliga o shooter, não vamos mais atirar
                    setPathState(PathState.DRIVE_TO_PARK);
                }
                break;
            // ==============================================================================

            case DRIVE_TO_PARK:
                follower.followPath(driveToParkPath, true);
                setPathState(PathState.WAITING_DRIVE_TO_PARK);
                break;

            case WAITING_DRIVE_TO_PARK:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 4.0) {
                    setPathState(PathState.FINISHED);
                }
                break;

            case FINISHED:
                shooterSub.setTargetRPM(0);
                intake.setPower(0);
                telemetry.addLine("Modo Autônomo Concluído e Seguro!");
                break;
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.resetTimer();
    }

    @Override
    public void init() {
        pathState = PathState.DRIVE_TO_SHOOT;
        pathTimer = new Timer();
        opmodeTimer = new Timer();

        follower = Constants.createFollower(hardwareMap);

        // Inicialização dos subsistemas
        shooterSub.init(hardwareMap);

        // INICIALIZAÇÃO E DEFINIÇÃO DO ID ALVO
        torreta360.init(hardwareMap);
        torreta360.setTargetTagID(20);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        // Direção invertida para que o valor positivo (1.0) puxe para dentro
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        buildPaths();
        follower.setPose(startPose);
    }

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(pathState);
    }

    @Override
    public void loop() {
        follower.update();
        statePathUpdate();

        // Atualiza o loop de controle do Shooter
        shooterSub.update();

        // Telemetria expandida para os novos sistemas
        telemetry.addData("Estado", pathState.toString());
        telemetry.addData("Tempo no Estado", "%.1f", pathTimer.getElapsedTimeSeconds());
        telemetry.addData("Tempo Total", "%.1f / 30.0", opmodeTimer.getElapsedTimeSeconds());

        telemetry.addLine("\n--- MIRA AUTOMÁTICA ---");
        telemetry.addData("ID Alvo Configurado", torreta360.getTargetTagID());
        telemetry.addData("Torreta Lock", torreta360.isTargetLocked() ? "SIM" : "NÃO");
        telemetry.addData("Erro (Tx)", "%.1f°", torreta360.getUltimoErro());

        telemetry.addLine("\n--- ODOMETRIA ---");
        telemetry.addData("X", "%.1f", follower.getPose().getX());
        telemetry.addData("Y", "%.1f", follower.getPose().getY());
        telemetry.addData("Graus", "%.1f", Math.toDegrees(follower.getPose().getHeading()));

        telemetry.update();
    }
}