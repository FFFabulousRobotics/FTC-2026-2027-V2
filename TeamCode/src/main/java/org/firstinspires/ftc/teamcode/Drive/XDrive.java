package org.firstinspires.ftc.teamcode.Drive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class XDrive {
    private DcMotorEx lf, lb, rf, rb;

    public void init(HardwareMap hardwareMap) {
        lf = hardwareMap.get(DcMotorEx.class, "lf");
        lb = hardwareMap.get(DcMotorEx.class, "lb");
        rf = hardwareMap.get(DcMotorEx.class, "rf");
        rb = hardwareMap.get(DcMotorEx.class, "rb");

        DcMotorEx[] motors = {lf, lb, rf, rb};
        for(DcMotorEx motor : motors) {
            motor.setPower(0.0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void update(Gamepad gamepad) {
        double forward = -gamepad.left_stick_y,
                strafe = -gamepad.left_stick_x,
                rotate = -gamepad.right_stick_x;

        double proportion = Math.max(
                Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate),
                1.0
        );

        double lfpower = (forward - strafe - rotate) / proportion,
               rfpower = (forward + strafe + rotate) / proportion,
               lbpower = (forward + strafe - rotate) / proportion,
               rbpower = (forward - strafe + rotate) / proportion;

        lf.setPower(lfpower);
        rf.setPower(rfpower);
        lb.setPower(lbpower);
        rb.setPower(rbpower);
    }
}
