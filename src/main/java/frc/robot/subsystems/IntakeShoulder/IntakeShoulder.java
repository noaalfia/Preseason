package frc.robot.subsystems.IntakeShoulder;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.IntakeConstants;

import frc.robot.subsystems.IntakeShoulder.IntakeShoulderIO.*;
import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.SignalLogger;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Seconds;
import java.util.function.DoubleSupplier;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

public class IntakeShoulder extends SubsystemBase {
    private final SysIdRoutine shoulderSysIdRoutine;
    private final IntakeShoulderIOInputs inputs;
    private final IntakeShoulderIO io;

    public IntakeShoulder(IntakeShoulderIO io) {
        this.io = io;
        inputs = new IntakeShoulderIOInputs();
        shoulderSysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Seconds.getBaseUnit()).of(IntakeConstants.SYSID_RAMP_RATE_V_PER_SEC),
                Volts.of(IntakeConstants.SYSID_MAX_VOLTAGE),
                Seconds.of(IntakeConstants.SYSID_TIMEOUT_SEC),
                (State) -> SignalLogger.writeString("SysIdShoulder_State", State.toString())),
            new SysIdRoutine.Mechanism(
                (volts) -> io.gateRunVolts(volts.in(Volts)),
                null,
                this
            )
        );
    }

    public Command setGatePosition(double position) {
        return new RunCommand(() -> io.setGatePosition(position), this);
    }

    public Command gateRunVolts(double volts) {
        return this.run(() -> io.gateRunVolts(volts));
    }

    public Command setGatePercentageOutput(double power) {
        return this.run(() -> io.setGatePercentageOutput(power));
    }

    public Command setGatePercentageOutput(DoubleSupplier power) {
        return this.run(() -> io.setGatePercentageOutput(power.getAsDouble()));
    }

    public Command open() {
        return new SequentialCommandGroup(
            setGatePosition(IntakeConstants.OPEN_POSITION).until(() -> io.isAtSetpoint()),
            setGatePercentageOutput(IntakeConstants.REST_POWER)
        );
    }

    public void keepCurrentPosition() {
        io.setGatePosition(inputs.gatePositionRotations);
    }

    public boolean isIntakeClosed() {
        return Math.abs(IntakeConstants.CLOSE_POSITION - inputs.gatePositionRotations) < IntakeConstants.TOLERANCE;
    }

    public Command close() {
        return new SequentialCommandGroup(
            setGatePosition(IntakeConstants.MAX_POSITION).until(() -> io.isAtSetpoint()),
            setGatePercentageOutput(IntakeConstants.REST_POWER)
        );
    }

    public Command keepConstantPosition() {
        return setGatePosition(inputs.gateSetpointRotations);
    }

    public Command resetShoulderPosition() {
        return setGatePosition(0);
    }

    public boolean isAtSetpoint() {
        return io.isAtSetpoint();
    }

    public double getGatePosition() {
        return inputs.gatePositionRotations;
    }

    public void setGatePercentageOutputFunction(double power) {
        io.setGatePercentageOutput(power);
    }

    public double getVelocityRPS() {
        return inputs.gateVelocityRPS;
    }

    public double getStatorCurrentAmps() {
        return inputs.gateAmps;
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return shoulderSysIdRoutine.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return shoulderSysIdRoutine.dynamic(direction);
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);

        Logger.recordOutput("IntakeShoulder/Gate/Setpoint", inputs.gateSetpointRotations);
        Logger.recordOutput("IntakeShoulder/Gate/Position", inputs.gatePositionRotations);
        Logger.recordOutput("IntakeShoulder/Gate/Velocity", inputs.gateVelocityRPS);
        Logger.recordOutput("IntakeShoulder/Gate/Is At Setpoint", io.isAtSetpoint());
        Logger.recordOutput("IntakeShoulder/Gate/Current AMPs", inputs.gateAmps);
        Logger.recordOutput("IntakeShoulder/Gate/Voltage", inputs.gateVoltage);
        Logger.recordOutput("IntakeShoulder/Gate/Power", inputs.gatePower);
    }

}
