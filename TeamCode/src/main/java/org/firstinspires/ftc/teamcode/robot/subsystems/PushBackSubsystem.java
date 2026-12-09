package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.robot.controllers.PushBackController;

public class PushBackSubsystem extends SubsystemBase {

    private final PushBackController pushbackController;
    private boolean open = false;

    public PushBackSubsystem(HardwareMap hardwareMap) {
        pushbackController = new PushBackController();
        pushbackController.initialize(hardwareMap, "pb", true);
        setOpen(false);
    }

    public PushBackController getController() {
        return pushbackController;
    }
    public void setOpen(boolean open) {
        this.open = open;
        pushbackController.setPbServo(open);
    }

    public void toggle() { setOpen(!open); }
    public boolean isOpen() { return open; }

    public void closis()  { pushbackController.setPbServo(false);  }
    public void open() { pushbackController.setPbServo(true);
    }
}