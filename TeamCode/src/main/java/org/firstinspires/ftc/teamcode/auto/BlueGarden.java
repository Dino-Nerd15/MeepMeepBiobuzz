package org.firstinspires.ftc.teamcode.auto;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PosePath;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.TankDrive;
import org.firstinspires.ftc.teamcode.tuning.TuningOpModes;

@Autonomous (name = "BlueGarden")
public class BlueGarden extends LinearOpMode {

    //Definir Chassis
    DcMotorEx RF;//Control Puerto 2
    DcMotorEx RB;//Control Puerto 3
    DcMotorEx LF;//Expansion Puerto 1
    DcMotorEx LB;//Expansion Puerto 0


    //Definir mecanismos
    DcMotorEx shooterPollen;
    DcMotorEx shooterNectar;
    DcMotorEx intake;


    double RPM_POLLEN = 4300;
    double RPM_NECTAR = 5500;


    double kP = 10.0;
    double TOLERANCIA_TICKS = 25;


    final double TICKS_POR_REV = 28;
    final double RPM_MAX_MOTOR = 6000;


    ElapsedTime shootReset=new ElapsedTime();


    //Definir Variables


    //Time
    private ElapsedTime runTime = new ElapsedTime();

    double rpmATicks(double rpm) {
        return rpm * TICKS_POR_REV / 60.0;
    }
    void rpmMotor(DcMotorEx motor){
        double maxTicks = rpmATicks(RPM_MAX_MOTOR);
        motor.setVelocityPIDFCoefficients(kP, 0 , 0, 32767.0/maxTicks);

    }

    @Override
    public void runOpMode() throws InterruptedException {




//Mapear Chassis
        RF = hardwareMap.get(DcMotorEx.class, "RF");
        RB = hardwareMap.get(DcMotorEx.class, "RB");
        LF = hardwareMap.get(DcMotorEx.class, "LF");
        LB = hardwareMap.get(DcMotorEx.class, "LB");




        //Mapear mecanismos
        shooterPollen=hardwareMap.get(DcMotorEx.class,"shooterPollen");
        shooterNectar=hardwareMap.get(DcMotorEx.class,"shooterNectar");
        intake=hardwareMap.get(DcMotorEx.class,"intake");


        //Invertir izq
        LF.setDirection(DcMotor.Direction.REVERSE);
        LB.setDirection(DcMotor.Direction.REVERSE);


        shooterPollen.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterPollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterNectar.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        //Brake
        //Brake Freno
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        LF.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        LB.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        RF.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        RB.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);


        LF.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        LB.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        RF.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        RB.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        Pose2d beginPose = new Pose2d (new Vector2d(-62, 8), (Math.toRadians(0)));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);
        //MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));


        VelConstraint slowVelConstraint = new VelConstraint() {
            @Override
            public double maxRobotVel(@NonNull Pose2dDual<Arclength> pose2dDual, @NonNull PosePath posePath, double v) {
                return 20;
            }
        };



        waitForStart();


    double velPollen = rpmATicks(RPM_POLLEN);
        double velNectar = rpmATicks(RPM_NECTAR);

        rpmMotor(shooterNectar);
        rpmMotor(shooterPollen);


                //GARDEN

//Biobuzz Auto FRONT-HIVE BLUE
                //shoot
        Action path = drive.actionBuilder(beginPose)
                .waitSeconds(5)
                //Alinear
                .lineToX(-52)
                //Pos to intake
                .strafeTo(new Vector2d(-52,83))
                .strafeTo(new Vector2d(-63,62))
                //Intake
                .waitSeconds(3)
                .strafeTo(new Vector2d(33,38))
                .turnTo(Math.toRadians(0))
                .strafeTo(new Vector2d(60,10))
                //Intake
                .waitSeconds(5)
                .strafeTo(new Vector2d(60,10))
                .build();
                Actions.runBlocking(new SequentialAction(path));






        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        if (TuningOpModes.DRIVE_CLASS.equals(MecanumDrive.class)) {
           MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

            waitForStart();

            while (opModeIsActive()) {
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(
                                -gamepad1.left_stick_y,
                                -gamepad1.left_stick_x
                        ),
                        -gamepad1.right_stick_x
                ));

                drive.updatePoseEstimate();

                Pose2d pose = drive.localizer.getPose();
                telemetry.addData("x", pose.position.x);
                telemetry.addData("y", pose.position.y);
                telemetry.addData("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
                telemetry.update();

                TelemetryPacket packet = new TelemetryPacket();
                packet.fieldOverlay().setStroke("#3F51B5");
                Drawing.drawRobot(packet.fieldOverlay(), pose);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);
            }
        }}}
