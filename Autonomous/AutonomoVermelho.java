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

@Autonomous(name = "Auto Vermelho Simples", group = "AutonomoVermelho")
public class AutonomoVermelho extends OpMode {

    private Follower follower;
    private Timer pathTimer;

    // --- SUBSISTEMAS ---
    private shooter shooterSub = new shooter();
    private shooter360v2 torreta360 = new shooter360v2();
    private DcMotorEx intake;

    public enum PathState {
        DRIVE_TO_SHOOT,
        WAITING_FOR_SHOOT_POS,
        AIM_AND_SHOOT,
        FINISHED
    }

    PathState pathState;

    private final Pose startPose = new Pose(20.26, 124.65, Math.toRadians(140));
    private final Pose shootPose = new Pose(59.50, 85.42, Math.toRadians(140));

    private PathChain driveToShootPath;

    public void buildsPaths() {
        driveToShootPath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPose.getHeading())
                .build();
    }

    public void statePathUpdate () {
        switch(pathState) {
            case DRIVE_TO_SHOOT:
                follower.followPath(driveToShootPath, true);
                shooterSub.setTargetRPM(2150);
                setPathState(PathState.WAITING_FOR_SHOOT_POS);
                break;

            case WAITING_FOR_SHOOT_POS:
                if(!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 1.5) {
                    torreta360.resetTimer();
                    setPathState(PathState.AIM_AND_SHOOT);
                }
                break;

            case AIM_AND_SHOOT:
                torreta360.update();
                double tempoNoEstado = pathTimer.getElapsedTimeSeconds();

                if (tempoNoEstado < 1.0) {
                    intake.setPower(0.0); // Espera mira estabilizar
                } else if (tempoNoEstado >= 1.0 && tempoNoEstado < 6.0) {
                    intake.setPower(-1.0); // Atira
                } else {
                    intake.setPower(0.0);
                    shooterSub.setTargetRPM(0);
                    setPathState(PathState.FINISHED);
                }
                break;

            case FINISHED:
                shooterSub.setTargetRPM(0);
                intake.setPower(0.0);
                telemetry.addLine("Modo Autônomo Concluído!");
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

        follower = Constants.createFollower(hardwareMap);
        shooterSub.init(hardwareMap);
        torreta360.init(hardwareMap);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        buildsPaths();
        follower.setPose(startPose);
    }

    @Override
    public void start() {
        setPathState(pathState);
    }

    @Override
    public void loop() {
        follower.update(); // OBRIGATÓRIO para o PedroPathing
        shooterSub.update();
        statePathUpdate();

        telemetry.addData("Estado", pathState.toString());
        telemetry.addData("X", "%.1f", follower.getPose().getX());
        telemetry.addData("Y", "%.1f", follower.getPose().getY());
        telemetry.update();
    }
}
