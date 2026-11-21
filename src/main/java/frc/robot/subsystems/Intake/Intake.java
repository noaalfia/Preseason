package frc.robot.subsystems.Intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.Intake.IntakeIO.IntakeIOInputs;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.Command;

public class Intake extends SubsystemBase {
    private final IntakeIOInputs inputs;
    private final IntakeIO io;

    public Intake(IntakeIO io) {
        this.io = io;
        inputs = new IntakeIOInputs();
    }

    public Command setSpinPercentageOutput(double power) {
        return this.run(() -> io.setSpinPercentageOutput(power));
    }

    public Command spinRunVolts(double volts) {
        return this.run(() -> io.spinRunVolts(volts));
    }

    public Command outtake() {
        return setSpinPercentageOutput(IntakeConstants.OUTTAKE_POWER);
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);

        Logger.recordOutput("Intake/Spin/Current AMPs", inputs.spinCurrentAmps);
        Logger.recordOutput("Intake/Spin/Velocity", inputs.spinVelocityRPS);
        Logger.recordOutput("Intake/Spin/Voltage", inputs.spinVoltage);
        Logger.recordOutput("Intake/Spin/Power", inputs.spinPower);
    }

}
