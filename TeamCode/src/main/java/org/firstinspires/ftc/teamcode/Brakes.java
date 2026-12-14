package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Driving", group = "TeleOp")
public class Brakes extends OpMode {

    private DcMotorEx lf, lb, rf, rb;
    private Servo brake;

    static final double BRAKE_ENGAGED    = 0.620;
    static final double BRAKE_DISENGAGED = BRAKE_ENGAGED - 0.115; // or + if reversed

    boolean manualHold = false, lastA = false;
    ElapsedTime idleTimer = new ElapsedTime();     // time since sticks/motors last active
    ElapsedTime releaseTimer = new ElapsedTime();  // time since brake last released

    double last_axial = 0.0, last_lateral = 0.0, last_yaw = 0.0;
    double MAX_CHANGE = 0.3;

    public double applyDeadzone(double joystick) {
        return Math.abs(joystick) < 0.1 ? 0.0 : joystick;
    }

    public double skew(double input, double last_input) {
        return Math.max(last_input - MAX_CHANGE, Math.min(last_input + MAX_CHANGE, input));
    }

    private boolean moving(DcMotorEx m) {
        return Math.abs(m.getVelocity()) > 10; // ticks per second
    }

    @Override
    public void init() {
        lf = hardwareMap.get(DcMotorEx.class, "leftfrontdrive");
        lb = hardwareMap.get(DcMotorEx.class, "leftbackdrive");
        rf = hardwareMap.get(DcMotorEx.class, "rightfrontdrive");
        rb = hardwareMap.get(DcMotorEx.class, "rightbackdrive");
        lf.setDirection(DcMotor.Direction.REVERSE);
        lb.setDirection(DcMotor.Direction.REVERSE);
        brake = hardwareMap.get(Servo.class, "brake");
        brake.setPosition(BRAKE_DISENGAGED);
    }

    @Override
    public void loop() {
        double axial = applyDeadzone(-gamepad1.left_stick_y);
        double lateral = applyDeadzone(gamepad1.left_stick_x);
        double yaw = applyDeadzone(gamepad1.right_stick_x);

        // ---- Brake ----
        if (gamepad1.a && !lastA) manualHold = !manualHold;
        lastA = gamepad1.a;

        boolean active = axial != 0 || lateral != 0 || yaw != 0
                || moving(lf) || moving(lb) || moving(rf) || moving(rb);
        if (active) idleTimer.reset();

        boolean brakeOn = manualHold || idleTimer.seconds() > 0.25;
        brake.setPosition(brakeOn ? BRAKE_ENGAGED : BRAKE_DISENGAGED);
        if (brakeOn) releaseTimer.reset();
        boolean canDrive = !brakeOn && releaseTimer.seconds() > 0.2; // let servo release first

        // ---- Drive ----
        axial   = Math.copySign(axial * axial, axial);
        lateral = Math.copySign(lateral * lateral, lateral);
        yaw     = Math.copySign(yaw * yaw, yaw);

        if (canDrive) {
            axial = skew(axial, last_axial);
            lateral = skew(lateral, last_lateral);
            yaw = skew(yaw, last_yaw);
        } else {
            axial = lateral = yaw = 0.0;
        }
        last_axial = axial; last_lateral = lateral; last_yaw = yaw;

        double lfP = axial + lateral + yaw;
        double rfP = axial - lateral - yaw;
        double lbP = axial - lateral + yaw;
        double rbP = axial + lateral - yaw;

        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lfP), Math.abs(rfP)),
                Math.max(Math.abs(lbP), Math.abs(rbP))));
        lf.setPower(lfP / max);
        rf.setPower(rfP / max);
        lb.setPower(lbP / max);
        rb.setPower(rbP / max);

        telemetry.addData("brake", brakeOn ? "ENGAGED" : "released");
        telemetry.update();
    }
}