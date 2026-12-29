package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Subsystems.Arm;
import org.firstinspires.ftc.teamcode.Subsystems.Indexer;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

public class Robot {
    public final Intake intake;
    public final Indexer indexer;
    public final Shooter shooter;
     public final Arm arm;

    public Robot(HardwareMap hardwareMap) {
        this.intake = new Intake(hardwareMap);
        this.indexer = new Indexer(hardwareMap);
        this.shooter = new Shooter(hardwareMap);
        this.arm = new Arm(hardwareMap);
    }
}