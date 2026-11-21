package frc.robot.commands;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulder;
import org.littletonrobotics.junction.Logger;

public class CloseAndHoldIntake extends Command {
    private final IntakeShoulder intakeShoulder;
    private final Debouncer stallDebouncer = new Debouncer(IntakeConstants.STALL_DEBOUNCE_TIME_SEC, Debouncer.DebounceType.kBoth);

    boolean velocityAboveThreshold = false;

    public CloseAndHoldIntake(IntakeShoulder intakeShoulder) {
        this.intakeShoulder = intakeShoulder;

        addRequirements(intakeShoulder);
    }

    @Override
    public void initialize() {
        velocityAboveThreshold = false;
        Logger.recordOutput("IntakeShoulder/Command/StallDetected", false);
    }

    @Override
    public void execute() {
        Logger.recordOutput("IntakeShoulder/Command/StallDetected", stallDebouncer.calculate(velocityAboveThreshold));
        Logger.recordOutput("IntakeShoulder/Command/velocityBelowThreshold", velocityAboveThreshold);

        
        if (stallDebouncer.calculate(velocityAboveThreshold)) {
            intakeShoulder.setGatePercentageOutputFunction(IntakeConstants.CLOSE_GATE_POWER);
            velocityAboveThreshold = intakeShoulder.getVelocityRPS() > IntakeConstants.STALL_VELOCITY_THRESHOLD_RPS;
        } else {
            intakeShoulder.keepCurrentPosition();
            velocityAboveThreshold = true;
        }
        
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        Logger.recordOutput("IntakeShoulder/Command/State", "IDLE");
        Logger.recordOutput("IntakeShoulder/Command/StallDetected", false);
    }
}
