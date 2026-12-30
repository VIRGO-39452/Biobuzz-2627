package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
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

    private final CRServo m_left;
    private final CRServo m_right;
    private final ElapsedTime m_timer = new ElapsedTime();

    // Rough stopping times (seconds) for ~90 deg swing from TOP (0 deg) to BOTTOM (90 deg).
    // Tune on the robot; split left/right if one side creeps or drags more.
    private static final double L_DOWN_TIME_SEC = 0.45; // verify this
    private static final double R_DOWN_TIME_SEC = 0.45; // verify this
    private static final double L_UP_TIME_SEC = 0.45;   // verify this
    private static final double R_UP_TIME_SEC = 0.45;   // verify this

    private static final double MOVE_POWER = 0.35; // verify this
    private static final double L_TOP_DEG = 0.0;
    private static final double L_BOTTOM_DEG = 90.0;
    private static final double R_TOP_DEG = 0.0;
    private static final double R_BOTTOM_DEG = 90.0;

    private State m_state = State.IDLE;

    public Arm(HardwareMap hardwareMap) {
        m_left = hardwareMap.get(CRServo.class, LEFT_ARM_MOTOR);
        m_right = hardwareMap.get(CRServo.class, RIGHT_ARM_MOTOR);

        m_left.setDirection(DcMotorSimple.Direction.FORWARD);
        m_right.setDirection(DcMotorSimple.Direction.REVERSE);
        stop();
    }

    public void startArmDown() {
        m_state = State.MOVING_DOWN;
        m_timer.reset();
        update();
    }

    public void startArmUp() {
        m_state = State.MOVING_UP;
        m_timer.reset();
        update();
    }

    /**
     * Call once per OpMode loop iteration so each CRServo stops at its rough time estimate.
     */
    public void update() {
        double elapsed = m_timer.seconds();

        switch (m_state) {
            case MOVING_DOWN:
                m_left.setPower(elapsed < L_DOWN_TIME_SEC ? MOVE_POWER : 0.0);
                m_right.setPower(elapsed < R_DOWN_TIME_SEC ? -MOVE_POWER : 0.0);
                if (elapsed >= Math.max(L_DOWN_TIME_SEC, R_DOWN_TIME_SEC)) {
                    m_state = State.IDLE;
                }
                break;

            case MOVING_UP:
                m_left.setPower(elapsed < L_UP_TIME_SEC ? -MOVE_POWER : 0.0);
                m_right.setPower(elapsed < R_UP_TIME_SEC ? MOVE_POWER : 0.0);
                if (elapsed >= Math.max(L_UP_TIME_SEC, R_UP_TIME_SEC)) {
                    m_state = State.IDLE;
                }
                break;

            case IDLE:
            default:
                stop();
                break;
        }
    }

    public void stop() {
        m_state = State.IDLE;
        m_left.setPower(0.0);
        m_right.setPower(0.0);
    }

    public boolean isBusy() {
        return m_state != State.IDLE;
    }

    public ArmLog logging() {
        return new ArmLog(
                m_left.getPower(),
                m_right.getPower()
        );
    }
}