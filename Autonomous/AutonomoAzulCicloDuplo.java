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

@Autonomous(name = "Auto Azul Longe", group = "AutonomoAzulCicloDuplo")
public class AutonomoAzulCicloDuplo extends OpMode {

    private Follower follower;
    private Timer pathTimer, opmodeTimer;

    // --- SUBSISTEMAS INTEGRADOS ---
    private shooter shooterSub = new shooter();
    private shooter360v2 torreta360 = new shooter360v2();

    private DcMotorEx intake;

    private static final double TEMPO_TOTAL_AUTONOMO = 30.0;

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
        FINISHED
    }

    PathState pathState;

    // --- POSES ESPELHADAS ---
    private final Pose startPose        = new Pose(45.00, 136.00, Math.toRadians(-90));
    private final Pose shootPose        = new Pose(68.54, 126.75, Math.toRadians(-120));
    private final Pose turnToArtifacts  = new Pose(68.54, 102.32, Math.toRadians(-180));
    private final Pose artifactsPose    = new Pose(52.30, 102.32, Math.toRadians(-180));
    private final Pose wallPushPose     = new Pose(18.31, 103.32, Math.toRadians(-180));
    private final Pose returnShootPose  = new Pose(68.54, 126.75, Math.toRadians(-120));

    // ================== PATHS ==================
    private PathChain driveToShootPath;
    private PathChain turnToArtifactsPath;
    private PathChain driveToArtifactsPath;
    private PathChain pushToWallPath;
    private PathChain returnToShootPath;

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
    }

    public void statePathUpdate() {

        // --- SISTEMA DE SEGURANÇA (PARAR CASO O TEMPO ACABE) ---
        if (opmodeTimer.getElapsedTimeSeconds() > (TEMPO_TOTAL_AUTONOMO - 0.5)
                && pathState != PathState.FINISHED) {
            intake.setPower(0);
            shooterSub.setTargetRPM(0);
            setPathState(PathState.FINISHED);
        }

        switch (pathState) {

            case DRIVE_TO_SHOOT:
                follower.followPath(driveToShootPath, true);
                shooterSub.setTargetRPM(6000);
                setPathState(PathState.WAITING_FOR_SHOOT_POS);
                break;

            case WAITING_FOR_SHOOT_POS:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 3.5) {
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT_PRELOAD);
                }
                break;

            case AIM_AND_SHOOT_PRELOAD:
                torreta360.update();

                double tempoPreload = pathTimer.getElapsedTimeSeconds();

                if (tempoPreload < 1.0) {
                    intake.setPower(0.0);
                } else if (tempoPreload >= 1.0 && tempoPreload < 2.5) {
                    intake.setPower(-1.0);
                } else {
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
                intake.setPower(-0.5);
                setPathState(PathState.WAITING_DRIVE_TO_ARTIFACTS);
                break;

            case WAITING_DRIVE_TO_ARTIFACTS:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.0) {
                    setPathState(PathState.PUSH_ARTIFACTS_TO_WALL);
                }
                break;

            case PUSH_ARTIFACTS_TO_WALL:
                follower.followPath(pushToWallPath, true);
                intake.setPower(-0.5);
                setPathState(PathState.WAITING_PUSH_TO_WALL);
                break;

            case WAITING_PUSH_TO_WALL:
                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 2.0) {
                    setPathState(PathState.RETURN_TO_SHOOT);
                }
                break;

            case RETURN_TO_SHOOT:
                follower.followPath(returnToShootPath, true);
                intake.setPower(-0.25);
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
                    intake.setPower(0.0);
                } else if (tempoBatch >= 1.0 && tempoBatch < 4.0) {
                    intake.setPower(-1.0);
                } else {
                    intake.setPower(0.0);
                    shooterSub.setTargetRPM(0);
                    setPathState(PathState.FINISHED); // Fim do ciclo, encerra aqui
                }
                break;

            case FINISHED:
                shooterSub.setTargetRPM(0);
                intake.setPower(0);
                telemetry.addLine("Modo Autônomo Azul Concluído e Parado!");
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

        shooterSub.init(hardwareMap);

        torreta360.init(hardwareMap);
        torreta360.setTargetTagID(24);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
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

        shooterSub.update();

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