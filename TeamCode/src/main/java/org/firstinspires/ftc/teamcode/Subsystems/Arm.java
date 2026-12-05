package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import static org.firstinspires.ftc.teamcode.Constants.LEFT_ARM_MOTOR;
import static org.firstinspires.ftc.teamcode.Constants.RIGHT_ARM_MOTOR;

import org.firstinspires.ftc.teamcode.Logging.ArmLog;

public class Arm {

    private final Servo m_left;
    private final Servo m_right;
    private double power;

    public Arm (HardwareMap hardwareMap) {
        m_left = hardwareMap.get(Servo.class, LEFT_ARM_MOTOR);
        m_right = hardwareMap.get(Servo.class, RIGHT_ARM_MOTOR);

        // TODO figure out which one is foward/reversed
        m_left.setDirection(Servo.Direction.FORWARD);
        m_right.setDirection(Servo.Direction.REVERSE);
    }

    public double stepArm() {
       double leftPos = m_left.getPosition();
       double rightPos = m_right.getPosition();

       leftPos += 0.01;
       rightPos -= 0.01;
    }

    public void stopArm() {

    }

    public ArmLog logging() {
        return new ArmLog(

        );
    }

}
