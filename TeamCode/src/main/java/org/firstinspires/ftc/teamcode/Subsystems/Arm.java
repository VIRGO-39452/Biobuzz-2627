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

    public Arm (HardwareMap hardwareMap) {
        m_left = hardwareMap.get(Servo.class, LEFT_ARM_MOTOR);
        m_right = hardwareMap.get(Servo.class, RIGHT_ARM_MOTOR);

        // TODO figure out which one is foward/reversed
        m_left.setDirection(Servo.Direction.REVERSE);
        m_right.setDirection(Servo.Direction.FORWARD);
    }

    public void stepArm(Constants.Direction direction) {
        // get current positions
        double leftPos = m_left.getPosition();
        double rightPos = m_right.getPosition();

        // calculate steps
        double leftStep = (m_left.MAX_POSITION - m_left.MIN_POSITION) / 60;
        double rightStep = (m_right.MAX_POSITION - m_right.MIN_POSITION) / 60;

        // move them
        switch (direction) {
            case DOWN:
                if (!(m_left.getPosition() <= m_left.MIN_POSITION)) m_left.setPosition(m_left.getPosition() + leftStep);
                if (!(m_right.getPosition() >= m_right.MAX_POSITION)) m_right.setPosition(m_right.getPosition() + rightStep);
                break;

            case UP:
                if (!(m_left.getPosition() >= m_left.MAX_POSITION)) m_left.setPosition(m_left.getPosition() + leftStep);
                if (!(m_right.getPosition() <= m_right.MIN_POSITION)) m_right.setPosition(m_right.getPosition() + rightStep);
                break;

            default:
                break;
        }

    }

    public ArmLog logging() {
        return new ArmLog(
                m_left.getPosition(),
                m_right.getPosition()
        );
    }
}
