package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import static org.firstinspires.ftc.teamcode.Constants.LEFT_ARM_MOTOR;
import static org.firstinspires.ftc.teamcode.Constants.RIGHT_ARM_MOTOR;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Logging.ArmLog;

public class Arm {

    private final Servo m_left;
    private final Servo m_right;

    private final double L_LEFT = 0.15; // verify this
    private final double L_RIGHT = 0.85; // verify this

    private final double R_LEFT = 0.85; // verify this
    private final double R_RIGHT = 0.15; // verify this

    public Arm (HardwareMap hardwareMap) {
        m_left = hardwareMap.get(Servo.class, LEFT_ARM_MOTOR);
        m_right = hardwareMap.get(Servo.class, RIGHT_ARM_MOTOR);

        // TODO figure out which one is foward/reversed
        m_left.setDirection(Servo.Direction.REVERSE);
        m_right.setDirection(Servo.Direction.FORWARD);
    }

    public void armDown() {
        m_right.setPosition(R_RIGHT);
        m_left.setPosition(L_LEFT);
    }

    public void armUp() {
        m_right.setPosition(R_LEFT);
        m_left.setPosition(L_RIGHT);
    }

    public ArmLog logging() {
        return new ArmLog(
                m_left.getPosition(),
                m_right.getPosition()
        );
    }
}
