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

@Autonomous(name = "Auto Azul Perto", group = "AutonomoAzul")
public class AutonomoAzul extends OpMode {

    private Follower follower;
    private Timer pathTimer, opmodeTimer;

    // --- SUBSISTEMAS INTEGRADOS ---
    private shooter shooterSub = new shooter();
    private shooter360v2 torreta360 = new shooter360v2();

    private DcMotorEx intake;

    // tempo total do autônomo e margem de segurança para garantir o park
    private static final double TEMPO_TOTAL_AUTONOMO = 30.0;
    private static final double MARGEM_PARA_PARK = 2.0;

    public enum PathState {
        DRIVE_TO_SHOOT,
        WAITING_FOR_SHOOT_POS,
        AIM_AND_SHOOT_1,
        TURN_LEFT,
        WAITING_FOR_TURN,
        DRIVE_FORWARD,
        WAITING_FOR_FORWARD,
        RETURN_TO_SHOOT,
        WAITING_FOR_RETURN_SHOOT,
        AIM_AND_SHOOT_2,
        // ===== terceiro ciclo =====
        TURN_TO_SECOND_ARTIFACTS,
        WAITING_FOR_TURN_2,
        DRIVE_TO_SECOND_ARTIFACTS,
        WAITING_FOR_SECOND_ARTIFACTS,
        RETURN_TO_SHOOT_2,
        WAITING_FOR_RETURN_SHOOT_2,
        AIM_AND_SHOOT_3,
        // ===========================
        DRIVE_TO_PARK,
        WAITING_FOR_PARK,
        FINISHED
    }

    PathState pathState;

    // --- POSES ESPELHADAS (Y = 144 - Y_original | Heading = -Heading_original) ---
    private final Pose startPose = new Pose(20.26, 19.35, Math.toRadians(-140));
    private final Pose shootPose = new Pose(59.50, 58.58, Math.toRadians(-140));
    private final Pose turnPose = new Pose(59.60, 58.58, Math.toRadians(-185));
    private final Pose forwardPose = new Pose(9.00, 58.58, Math.toRadians(-185));
    private final Pose returnShootPose = new Pose(59.50, 58.58, Math.toRadians(-140));

    // Poses espelhadas do terceiro ciclo
    private final Pose turnPose2 = new Pose(59.50, 58.58, Math.toRadians(-210));
    private final Pose secondArtifactsPose = new Pose(0.0, 144.0, Math.toRadians(-180));

    // Caminhos do PedroPathing
    private PathChain driveToShootPath, turnPath, driveForwardPath, returnToShootPath, driveToParkPath;

    // Caminhos do terceiro ciclo
    private PathChain turnToSecondArtifactsPath, driveToSecondArtifactsPath, returnToShootPath2;

    public void buildsPaths() {
        driveToShootPath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPose.getHeading())
                .build();

        turnPath = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, turnPose))
                .setLinearHeadingInterpolation(shootPose.getHeading(), turnPose.getHeading())
                .build();

        driveForwardPath = follower.pathBuilder()
                .addPath(new BezierLine(turnPose, forwardPose))
                .setLinearHeadingInterpolation(turnPose.getHeading(), forwardPose.getHeading())
                .build();

        returnToShootPath = follower.pathBuilder()
                .addPath(new BezierLine(forwardPose, returnShootPose))
                .setLinearHeadingInterpolation(forwardPose.getHeading(), returnShootPose.getHeading())
                .build();

        // ===== Caminhos do terceiro ciclo =====
        turnToSecondArtifactsPath = follower.pathBuilder()
                .addPath(new BezierLine(returnShootPose, turnPose2))
                .setLinearHeadingInterpolation(returnShootPose.getHeading(), turnPose2.getHeading())
                .build();

        driveToSecondArtifactsPath = follower.pathBuilder()
                .addPath(new BezierLine(turnPose2, secondArtifactsPose))
                .setLinearHeadingInterpolation(turnPose2.getHeading(), secondArtifactsPose.getHeading())
                .build();

        returnToShootPath2 = follower.pathBuilder()
                .addPath(new BezierLine(secondArtifactsPose, returnShootPose))
                .setLinearHeadingInterpolation(secondArtifactsPose.getHeading(), returnShootPose.getHeading())
                .build();
    }

    public void statePathUpdate() {

        if (opmodeTimer.getElapsedTimeSeconds() > (TEMPO_TOTAL_AUTONOMO - MARGEM_PARA_PARK)
                && pathState != PathState.DRIVE_TO_PARK
                && pathState != PathState.WAITING_FOR_PARK
                && pathState != PathState.FINISHED) {
            intake.setPower(0.0);
            shooterSub.setTargetRPM(0);
            setPathState(PathState.DRIVE_TO_PARK);
        }

        switch(pathState) {
            case DRIVE_TO_SHOOT:
                follower.followPath(driveToShootPath, true);
                shooterSub.setTargetRPM(2150);
                setPathState(PathState.WAITING_FOR_SHOOT_POS);
                break;

            case WAITING_FOR_SHOOT_POS:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.5) {
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT_1);
                }
                break;

            case AIM_AND_SHOOT_1:
                torreta360.update();

                double tempoNoEstado = pathTimer.getElapsedTimeSeconds();

                if (tempoNoEstado < 1.0) {
                    intake.setPower(0.0);
                }
                else if (tempoNoEstado >= 1.0 && tempoNoEstado < 3.0) {
                    intake.setPower(-1.0);
                }
                else {
                    intake.setPower(0.0);
                    shooterSub.setTargetRPM(0);
                    setPathState(PathState.TURN_LEFT);
                }
                break;

            case TURN_LEFT:
                follower.followPath(turnPath, true);
                setPathState(PathState.WAITING_FOR_TURN);
                break;

            case WAITING_FOR_TURN:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 2.0) {
                    setPathState(PathState.DRIVE_FORWARD);
                }
                break;

            case DRIVE_FORWARD:
                follower.followPath(driveForwardPath, true);
                intake.setPower(-0.5);
                setPathState(PathState.WAITING_FOR_FORWARD);
                break;

            case WAITING_FOR_FORWARD:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.8) {
                    intake.setPower(-0.4);
                    setPathState(PathState.RETURN_TO_SHOOT);
                }
                break;

            case RETURN_TO_SHOOT:
                follower.followPath(returnToShootPath, true);
                if (pathTimer.getElapsedTimeSeconds() > 0.5) {
                    intake.setPower(0.4);
                }
                setPathState(PathState.WAITING_FOR_RETURN_SHOOT);
                break;

            case WAITING_FOR_RETURN_SHOOT:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 2.5) {
                    shooterSub.setTargetRPM(3150);
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT_2);
                }
                break;

            case AIM_AND_SHOOT_2:
                torreta360.update();

                double tempoNoEstado2 = pathTimer.getElapsedTimeSeconds();

                if (tempoNoEstado2 < 0.5) {
                    intake.setPower(0.5);
                }
                else if (tempoNoEstado2 >= 0.5 && tempoNoEstado2 < 1.0) {
                    intake.setPower(0.0);
                }
                else if (tempoNoEstado2 >= 1.0 && tempoNoEstado2 < 5.0) {
                    intake.setPower(-1.0);
                }
                else {
                    intake.setPower(0.0);
                    setPathState(PathState.TURN_TO_SECOND_ARTIFACTS);
                }
                break;

            case TURN_TO_SECOND_ARTIFACTS:
                follower.followPath(turnToSecondArtifactsPath, true);
                setPathState(PathState.WAITING_FOR_TURN_2);
                break;

            case WAITING_FOR_TURN_2:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 2.0) {
                    setPathState(PathState.DRIVE_TO_SECOND_ARTIFACTS);
                }
                break;

            case DRIVE_TO_SECOND_ARTIFACTS:
                follower.followPath(driveToSecondArtifactsPath, true);
                intake.setPower(-0.5);
                setPathState(PathState.WAITING_FOR_SECOND_ARTIFACTS);
                break;

            case WAITING_FOR_SECOND_ARTIFACTS:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.8) {
                    intake.setPower(-0.4);
                    setPathState(PathState.RETURN_TO_SHOOT_2);
                }
                break;

            case RETURN_TO_SHOOT_2:
                follower.followPath(returnToShootPath2, true);
                if (pathTimer.getElapsedTimeSeconds() > 0.5) {
                    intake.setPower(0.4);
                }
                setPathState(PathState.WAITING_FOR_RETURN_SHOOT_2);
                break;

            case WAITING_FOR_RETURN_SHOOT_2:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 2.5) {
                    shooterSub.setTargetRPM(3150);
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT_3);
                }
                break;

            case AIM_AND_SHOOT_3:
                torreta360.update();

                double tempoNoEstado3 = pathTimer.getElapsedTimeSeconds();

                if (tempoNoEstado3 < 0.5) {
                    intake.setPower(0.5);
                }
                else if (tempoNoEstado3 >= 0.5 && tempoNoEstado3 < 1.0) {
                    intake.setPower(0.0);
                }
                else if (tempoNoEstado3 >= 1.0 && tempoNoEstado3 < 5.0) {
                    intake.setPower(-1.0);
                }
                else {
                    intake.setPower(0.0);
                    setPathState(PathState.DRIVE_TO_PARK);
                }
                break;

            case DRIVE_TO_PARK:
                shooterSub.setTargetRPM(0);
                if (driveToParkPath != null) {
                    follower.followPath(driveToParkPath, true);
                }
                setPathState(PathState.WAITING_FOR_PARK);
                break;

            case WAITING_FOR_PARK:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 4.0) {
                    setPathState(PathState.FINISHED);
                }
                break;

            case FINISHED:
                shooterSub.setTargetRPM(0);
                intake.setPower(0.0);
                telemetry.addLine("Modo Autônomo Azul Concluído!");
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

        buildsPaths();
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

        telemetry.addData("Estado Atual", pathState.toString());
        telemetry.addData("Tempo no Estado", "%.1f s", pathTimer.getElapsedTimeSeconds());
        telemetry.addData("Tempo Total", "%.1f s", opmodeTimer.getElapsedTimeSeconds());

        telemetry.addLine("\n--- MIRA AUTOMÁTICA ---");
        telemetry.addData("Torreta Lock", torreta360.isTargetLocked() ? "SIM" : "NÃO");
        telemetry.addData("Erro (Tx)", "%.1f°", torreta360.getUltimoErro());

        telemetry.addLine("\n--- ODOMETRIA ---");
        telemetry.addData("X", "%.1f", follower.getPose().getX());
        telemetry.addData("Y", "%.1f", follower.getPose().getY());
        telemetry.addData("Graus", "%.1f", Math.toDegrees(follower.getPose().getHeading()));

        telemetry.update();
    }
}