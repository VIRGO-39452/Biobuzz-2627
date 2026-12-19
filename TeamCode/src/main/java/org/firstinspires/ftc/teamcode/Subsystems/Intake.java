package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Constants.LEFT_INTAKE;
import static org.firstinspires.ftc.teamcode.Constants.RIGHT_INTAKE;
import static org.firstinspires.ftc.teamcode.Constants.YELLOW_JACKET_INTAKE;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ElectricalSafeguards;
import org.firstinspires.ftc.teamcode.Logging.IntakeLog;

public class Intake implements ElectricalSafeguards {
    private final CRServo m_left;
    private final CRServo m_right;
    private final DcMotorEx m_yellowjacket;
    private double power;
    private final ElapsedTime brownoutTimer = new ElapsedTime();

    // TODO fix brownout and stalling code (its not functional right now)
    public Intake(HardwareMap hardwareMap) {
        m_left = hardwareMap.get(CRServo.class, LEFT_INTAKE);
        m_right = hardwareMap.get(CRServo.class, RIGHT_INTAKE);
        m_yellowjacket = hardwareMap.get(DcMotorEx.class, YELLOW_JACKET_INTAKE);

        m_yellowjacket.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_yellowjacket.setDirection(DcMotorSimple.Direction.FORWARD);
        m_yellowjacket.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    public void runIntake(double power) {

        this.power = power;

        m_left.setPower(power);
        m_right.setPower(-power);
        m_yellowjacket.setPower(power); // high gear ratio makes little motor revolving = HUGE intake spin
    }

    public void stopIntake() {
        this.power = 0.0;

        m_left.setPower(0.0);
        m_right.setPower(0.0);
        m_yellowjacket.setPower(0.0);
    }

    @Override
    public boolean isStalled() {}

    @Override
    public boolean isBrownout() {}

    @Override
    public double getVoltage() {}

    @Override
    public double getCurrent() {}

    public IntakeLog logging() {
        return new IntakeLog(
                Math.abs(m_left.getPower()) > 0.001,
                Math.abs(m_right.getPower()) > 0.001,
                Math.abs(m_yellowjacket.getPower()) > 0.001,
                this.power
        );
    }
}
