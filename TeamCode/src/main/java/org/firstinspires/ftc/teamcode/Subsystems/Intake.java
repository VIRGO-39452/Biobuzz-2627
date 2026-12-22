package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Constants.CONTROL_HUB;
import static org.firstinspires.ftc.teamcode.Constants.YELLOW_JACKET_INTAKE;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ElectricalSafeguards;
import org.firstinspires.ftc.teamcode.Logging.IntakeLog;

public class Intake implements ElectricalSafeguards {
    private final DcMotorEx m_yellowjacket;
    private final VoltageSensor m_voltageSensor;
    public static final int MAX_COOLDOWN_RETRIES = 2;
    public int numRetries = 0;

    private double power;

    // TODO fix brownout and stalling code (its not functional right now)
    public Intake(HardwareMap hardwareMap) {
        m_yellowjacket = hardwareMap.get(DcMotorEx.class, YELLOW_JACKET_INTAKE);

        m_voltageSensor = hardwareMap.get(VoltageSensor.class, CONTROL_HUB);
        m_yellowjacket.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        m_yellowjacket.setDirection(DcMotorSimple.Direction.FORWARD);
        m_yellowjacket.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    public void runIntake(double power) {


        this.power = power;
        m_yellowjacket.setPower(power); // high gear ratio makes little motor revolving = HUGE intake spin
    }

    public void stopIntake() {
        this.power = 0.0;

        m_yellowjacket.setPower(0.0);
    }

    @Override
    public boolean isStalled() {

    }

    @Override
    public boolean isBrownout() {}

    public boolean isOverCurrent() {}

    @Override
    public double getVoltage() {}

    @Override
    public double getCurrent() {}

    public IntakeLog logging() {
        return new IntakeLog(
                Math.abs(m_yellowjacket.getPower()) > 0.001,
                this.power
        );
    }
}
