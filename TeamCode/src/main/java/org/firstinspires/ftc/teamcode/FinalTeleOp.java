package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "BIOBUZZ Final TeleOp", group = "TeleOp")
public class FinalTeleOp extends OpMode {

    // biobuzz motor declarations

    // mecanum drivetrain
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // intake and transfer
    private DcMotor intakeTransfer;
   // (unused for now) private DcMotor transfer;

    // dual flywheel
    private DcMotorEx flywheel1;
    private DcMotorEx flywheel2;


    // flywheel configuration

    // standalone gobilda 5000 series
    // 28 encoder counts per revolution
    // 1 to 1 direct drive

    private static final double Flywheel_TPR = 28.0;

    // default shooting speed
    private double Target_RPM = 3000;

    private static final double RPM_Step = 50;

    // minimum speed required before feeding
    private static final double Min_Shoot_RPM = 500;

    // readiness window in ticks per second
    private static final double Ready_Below = 50;
    private static final double Ready_Above = 100;

    // time flywheel must remain within speed window
    private static final double Settle_Time = 0.15;

    // velocity filter
    private static final double Filter_Alpha = 0.25;


    // flywheel pidf constants

    // keep custom pidf disabled until values
    // have been obtained from pidftest

    private static final boolean USE_CUSTOM_PIDF = false;

    // flywheel one
    private static final double FLYWHEEL1_P = 0.0;
    private static final double FLYWHEEL1_I = 0.0;
    private static final double FLYWHEEL1_D = 0.0;
    private static final double FLYWHEEL1_F = 0.0;

    // flywheel two
    private static final double FLYWHEEL2_P = 0.0;
    private static final double FLYWHEEL2_I = 0.0;
    private static final double FLYWHEEL2_D = 0.0;
    private static final double FLYWHEEL2_F = 0.0;


    // intake and transfer configuration

    private static final double INTAKETRANSFER_POWER = 1.0;
    // (UNUSED FOR NOW) private static final double TRANSFER_POWER = 1.0;


    // shooter control variables

    // true means press to toggle
    // false means hold trigger to shoot

    private boolean Toggle_Mode = true;

    private boolean Shooter_On = false;

    private boolean Last_Fire = false;
    private boolean Last_Mode_Btn = false;

    private boolean Last_Dpad_Up = false;
    private boolean Last_Dpad_Down = false;


    // flywheel readiness

    private boolean Ready = false;

    private boolean turretLaunching = false;

    private double Filtered_Velocity1 = 0;
    private double Filtered_Velocity2 = 0;

    private final ElapsedTime Settle_Timer =
            new ElapsedTime();


    // rpm conversion

    private double rpmToTps(double RPM) {

        return (RPM / 60.0) * Flywheel_TPR;
    }

    private double tpsToRpm(double TPS) {

        return (Math.abs(TPS) / Flywheel_TPR) * 60.0;
    }


    // initialisation

    @Override
    public void init() {

        // movement motors

        frontLeft = hardwareMap.get(
                DcMotor.class, "frontLeft");

        frontRight = hardwareMap.get(
                DcMotor.class, "frontRight");

        backLeft = hardwareMap.get(
                DcMotor.class, "backLeft");

        backRight = hardwareMap.get(
                DcMotor.class, "backRight");


        // intake and transfer

        intakeTransfer = hardwareMap.get(
                DcMotor.class, "intakeTransfer");

        // transfer = hardwareMap.get(
         //       DcMotor.class, "transfer");
      //  (UNUSED FOR NOW)

        // flywheel motors

        flywheel1 = hardwareMap.get(
                DcMotorEx.class, "flywheel");

        flywheel2 = hardwareMap.get(
                DcMotorEx.class, "flywheel2");


        // motor directions

        // drivetrain

        frontLeft.setDirection(
                DcMotorSimple.Direction.REVERSE);

        backLeft.setDirection(
                DcMotorSimple.Direction.REVERSE);

        frontRight.setDirection(
                DcMotorSimple.Direction.FORWARD);

        backRight.setDirection(
                DcMotorSimple.Direction.FORWARD);


        // intake and transfer

        intakeTransfer.setDirection(
                DcMotorSimple.Direction.FORWARD);

       // transfer.setDirection(
        //        DcMotorSimple.Direction.FORWARD);


        // flywheel one forward

        flywheel1.setDirection(
                DcMotorSimple.Direction.FORWARD);

        // flywheel two reversed

        flywheel2.setDirection(
                DcMotorSimple.Direction.REVERSE);


        // zero power behaviour

        // drivetrain

        frontLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        frontRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);


        // intake and transfer

        intakeTransfer.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

      //  transfer.setZeroPowerBehavior(
        //        DcMotor.ZeroPowerBehavior.BRAKE);


        // flywheels

        flywheel1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        flywheel2.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);


        // motor modes

        // drivetrain

        frontLeft.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontRight.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        backLeft.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        backRight.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // intake and transfer

        intakeTransfer.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

     //   transfer.setMode(
       //         DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // flywheels
        // keep velocity mode active for pidf control

        flywheel1.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel2.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);


        // apply custom pidf if enabled

        if (USE_CUSTOM_PIDF) {

            flywheel1.setVelocityPIDFCoefficients(
                    FLYWHEEL1_P,
                    FLYWHEEL1_I,
                    FLYWHEEL1_D,
                    FLYWHEEL1_F
            );

            flywheel2.setVelocityPIDFCoefficients(
                    FLYWHEEL2_P,
                    FLYWHEEL2_I,
                    FLYWHEEL2_D,
                    FLYWHEEL2_F
            );
        }


        // ensure everything starts stopped

        flywheel1.setPower(0);
        flywheel2.setPower(0);

        intakeTransfer.setPower(0);
       //(UNUSED FOR NOW) transfer.setPower(0);


        Settle_Timer.reset();

        telemetry.addData(
                "Status", "BIOBUZZ Initialized!");

        telemetry.addData(
                "Flywheel PIDF",
                USE_CUSTOM_PIDF ? "CUSTOM" : "CONTROLLER DEFAULTS");

        telemetry.update();
    }


    // main control loop

    @Override
    public void loop() {

        // movement controls gamepad one

        double y = -gamepad1.left_stick_y;

        double x = gamepad1.left_stick_x;

        double rotation = gamepad1.right_stick_x;


        // mecanum power calculation

        double denominator = Math.max(
                Math.abs(y) +
                        Math.abs(x) +
                        Math.abs(rotation),
                1.0
        );


        double frontLeftPower =
                (y + x + rotation) / denominator;

        double frontRightPower =
                (y - x - rotation) / denominator;

        double backLeftPower =
                (y - x + rotation) / denominator;

        double backRightPower =
                (y + x - rotation) / denominator;


        // slow mode gamepad one right bumper

        double speedMultiplier =
                gamepad1.right_bumper ? 0.35 : 1.0;


        // apply drivetrain power

        frontLeft.setPower(
                frontLeftPower * speedMultiplier);

        frontRight.setPower(
                frontRightPower * speedMultiplier);

        backLeft.setPower(
                backLeftPower * speedMultiplier);

        backRight.setPower(
                backRightPower * speedMultiplier);


        // shooter controls gamepad one

        // right trigger activates shooter

        boolean Fire = gamepad1.right_trigger > 0.5;

        // back button swaps toggle and hold mode

        boolean Mode_Btn = gamepad1.back;


        // toggle shooting mode

        if (Mode_Btn && !Last_Mode_Btn) {

            Toggle_Mode = !Toggle_Mode;

            Shooter_On = false;
        }


        // toggle mode

        if (Toggle_Mode) {

            if (Fire && !Last_Fire) {

                Shooter_On = !Shooter_On;
            }

        } else {

            // hold mode

            Shooter_On = Fire;
        }


        // rpm adjustment

        if (gamepad1.dpad_up && !Last_Dpad_Up) {

            Target_RPM += RPM_Step;
        }

        if (gamepad1.dpad_down && !Last_Dpad_Down) {

            Target_RPM = Math.max(
                    0,
                    Target_RPM - RPM_Step
            );
        }


        // update button history

        Last_Fire = Fire;

        Last_Mode_Btn = Mode_Btn;

        Last_Dpad_Up = gamepad1.dpad_up;

        Last_Dpad_Down = gamepad1.dpad_down;


        // dual flywheel control

        double Target_TPS = rpmToTps(Target_RPM);


        // run both flywheels at target velocity

        if (Shooter_On && Target_RPM > 0) {

            flywheel1.setVelocity(Target_TPS);

            flywheel2.setVelocity(Target_TPS);

        } else {

            flywheel1.setPower(0);

            flywheel2.setPower(0);
        }


        // read actual motor velocities

        double Raw_Velocity1 = Math.abs(
                flywheel1.getVelocity());

        double Raw_Velocity2 = Math.abs(
                flywheel2.getVelocity());


        // low pass filtering

        Filtered_Velocity1 =
                (Filter_Alpha * Raw_Velocity1)
                        + ((1.0 - Filter_Alpha) * Filtered_Velocity1);

        Filtered_Velocity2 =
                (Filter_Alpha * Raw_Velocity2)
                        + ((1.0 - Filter_Alpha) * Filtered_Velocity2);


        // flywheel readiness detection

        // both flywheels must be within the target window

        boolean In_Window1 =
                Filtered_Velocity1 >= Target_TPS - Ready_Below
                        &&
                        Filtered_Velocity1 <= Target_TPS + Ready_Above;

        boolean In_Window2 =
                Filtered_Velocity2 >= Target_TPS - Ready_Below
                        &&
                        Filtered_Velocity2 <= Target_TPS + Ready_Above;


        boolean In_Window =
                Shooter_On
                        &&
                        Target_RPM >= Min_Shoot_RPM
                        &&
                        In_Window1
                        &&
                        In_Window2;


        // reset settling timer if either motor
        // leaves the required speed window

        if (!In_Window) {

            Settle_Timer.reset();
        }


        // both motors must remain stable for settle time

        Ready = In_Window &&
                Settle_Timer.seconds() >= Settle_Time;


        // turret launch state

        // shooting feed sequence becomes active
        // once the flywheels are ready

        turretLaunching = Shooter_On && Ready;


        // intake and transfer

        // manual control gamepad two right bumper

        boolean Manual_Intake =
                gamepad2.right_bumper;


        // automatic control when turret is ready to feed

        boolean Intake_Active =
                Manual_Intake || turretLaunching;


        // run both motors together

        intakeTransfer.setPower(
                Intake_Active ? INTAKETRANSFER_POWER : 0.0);

       // transfer.setPower(
       //         Intake_Active ? TRANSFER_POWER : 0.0);


        // telemetry

        telemetry.addLine(
                "========== BIOBUZZ ==========");


        // drivetrain telemetry

        telemetry.addLine("--- DRIVETRAIN ---");

        telemetry.addData(
                "Speed Multiplier",
                "%.2f", speedMultiplier);

        telemetry.addData(
                "Front Left",
                "%.2f", frontLeftPower * speedMultiplier);

        telemetry.addData(
                "Front Right",
                "%.2f", frontRightPower * speedMultiplier);

        telemetry.addData(
                "Back Left",
                "%.2f", backLeftPower * speedMultiplier);

        telemetry.addData(
                "Back Right",
                "%.2f", backRightPower * speedMultiplier);


        // shooter telemetry

        telemetry.addLine("--- SHOOTER ---");

        telemetry.addData(
                "Shoot Mode",
                Toggle_Mode ? "TOGGLE" : "HOLD");

        telemetry.addData(
                "Shooter",
                Shooter_On ? "ON" : "OFF");

        telemetry.addData(
                "Target RPM",
                "%.0f", Target_RPM);


        // flywheel velocity telemetry

        telemetry.addLine("--- FLYWHEEL VELOCITY ---");

        telemetry.addData(
                "Flywheel 1",
                "%.0f RPM (filtered) / %.0f RPM (raw)",
                tpsToRpm(Filtered_Velocity1),
                tpsToRpm(Raw_Velocity1)
        );

        telemetry.addData(
                "Flywheel 2",
                "%.0f RPM (filtered) / %.0f RPM (raw)",
                tpsToRpm(Filtered_Velocity2),
                tpsToRpm(Raw_Velocity2)
        );


        telemetry.addData(
                "Flywheel 1 Error",
                "%.0f RPM",
                Target_RPM - tpsToRpm(Filtered_Velocity1)
        );

        telemetry.addData(
                "Flywheel 2 Error",
                "%.0f RPM",
                Target_RPM - tpsToRpm(Filtered_Velocity2)
        );


        // flywheel readiness telemetry

        telemetry.addLine("--- SHOOTING READINESS ---");

        telemetry.addData(
                "Flywheel 1 In Window",
                In_Window1);

        telemetry.addData(
                "Flywheel 2 In Window",
                In_Window2);

        telemetry.addData(
                "Ready to Feed",
                Ready);

        telemetry.addData(
                "Turret Launching",
                turretLaunching);


        // pidf information

        telemetry.addLine("--- PIDF CONFIGURATION ---");

        telemetry.addData(
                "PIDF Mode",
                USE_CUSTOM_PIDF ? "CUSTOM" : "CONTROLLER DEFAULTS");


        PIDFCoefficients PIDF1 =
                flywheel1.getPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients PIDF2 =
                flywheel2.getPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER);


        telemetry.addData(
                "Flywheel 1 PIDF",
                "P %.4f | I %.4f | D %.4f | F %.4f",
                PIDF1.p, PIDF1.i, PIDF1.d, PIDF1.f
        );

        telemetry.addData(
                "Flywheel 2 PIDF",
                "P %.4f | I %.4f | D %.4f | F %.4f",
                PIDF2.p, PIDF2.i, PIDF2.d, PIDF2.f
        );


        // intake and transfer telemetry

        telemetry.addLine("--- INTAKE / TRANSFER ---");

        telemetry.addData(
                "Intake",
                intakeTransfer.getPower() > 0 ? "RUNNING" : "STOPPED");

     //   telemetry.addData(
        //        "Transfer",
           //     transfer.getPower() > 0 ? "RUNNING" : "STOPPED");
        //(UNUSED FOR NOW)


        telemetry.addData(
                "Feed Source",
                Manual_Intake && turretLaunching
                        ? "MANUAL + AUTO"
                        : turretLaunching
                          ? "AUTO - TURRET"
                          : Manual_Intake
                            ? "MANUAL"
                            : "OFF"
        );


        // motor directions

        telemetry.addLine("--- MOTOR DIRECTIONS ---");

        telemetry.addData(
                "Flywheel 1",
                flywheel1.getDirection());

        telemetry.addData(
                "Flywheel 2",
                flywheel2.getDirection());


        telemetry.update();
    }


    // stop all motors

    @Override
    public void stop() {

        // drivetrain

        if (frontLeft != null) frontLeft.setPower(0);

        if (frontRight != null) frontRight.setPower(0);

        if (backLeft != null) backLeft.setPower(0);

        if (backRight != null) backRight.setPower(0);


        // intake and transfer

        if (intakeTransfer != null) intakeTransfer.setPower(0);

       // if (transfer != null) transfer.setPower(0);
     //   (UNUSED FOR NOW)


        // flywheels

        if (flywheel1 != null) flywheel1.setPower(0);

        if (flywheel2 != null) flywheel2.setPower(0);
    }
}
