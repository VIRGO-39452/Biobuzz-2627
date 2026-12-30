package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.Utility.Constants.LEFT_ARM_MOTOR;
import static org.firstinspires.ftc.teamcode.Utility.Constants.RIGHT_ARM_MOTOR;

import org.firstinspires.ftc.teamcode.Logging.ArmLog;

public class Arm {

    public enum State {
        IDLE,
        MOVING_DOWN,
        MOVING_UP
    }

    private final Servo m_left;
    private final Servo m_right;
    private final ElapsedTime m_timer = new ElapsedTime();

    // Time (seconds) to allow the arm to finish swinging ~90 deg before isBusy() becomes false.
    // Tune on the robot if autonomous moves on too early.
    private static final double MOVE_TIME_SEC = 0.45;

    // 300 deg total servo range -> 0.30 difference = 90 deg swing.
    // Tune TOP_POS so the arm rests safely at the top, then keep BOTTOM_POS 0.30 away.
    private static final double L_TOP_POS = 0.20;
    private static final double L_BOTTOM_POS = 0.50;
    private static final double R_TOP_POS = 0.20;
    private static final double R_BOTTOM_POS = 0.50;

    private State m_state = State.IDLE;

    public Arm(HardwareMap hardwareMap) {
        m_left = hardwareMap.get(Servo.class, LEFT_ARM_MOTOR);
        m_right = hardwareMap.get(Servo.class, RIGHT_ARM_MOTOR);

        // If your servos are mounted facing opposite directions on the arm, keep one REVERSE.
        // If they are mounted facing the same way, set both to FORWARD.
        m_left.setDirection(Servo.Direction.FORWARD);
        m_right.setDirection(Servo.Direction.REVERSE);

        // Snap to starting UP position on INIT
        startArmUp();
    }

    public void startArmDown() {
        m_state = State.MOVING_DOWN;
        m_timer.reset();
        m_left.setPosition(L_BOTTOM_POS);
        m_right.setPosition(R_BOTTOM_POS);
    }

    public void startArmUp() {
        m_state = State.MOVING_UP;
        m_timer.reset();
        m_left.setPosition(L_TOP_POS);
        m_right.setPosition(R_TOP_POS);
    }

    /**
     * Call once per OpMode loop iteration so isBusy() resets to IDLE after the move finishes.
     * Note: Servos actively hold their last commanded position even when state returns to IDLE.
     */
    public void update() {
        if (m_state != State.IDLE && m_timer.seconds() >= MOVE_TIME_SEC) {
            m_state = State.IDLE;
        }
    }

    public void stop() {
        m_state = State.IDLE;
        // Standard angular servos hold their target angle automatically; do NOT set position to 0.0 here.
    }

    public boolean isBusy() {
        return m_state != State.IDLE;
    }

    public ArmLog logging() {
        return new ArmLog(
                m_left.getPosition(),
                m_right.getPosition()
        );
    }
}
