package frc.robot.subsystems.Indexer;


import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Indexer.IndexerIO.IndexerIOInputs;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;

public class Indexer extends SubsystemBase {
    private final IndexerIOInputs inputs;
    private final IndexerIO io;

    public Indexer(IndexerIO io) {
        this.io = io;
        inputs = new IndexerIOInputs();
    }

    public Command setSpinPercentageOutput(double power) {
        return this.run(() -> io.setSpinPercentageOutput(power));
    }

    public Command setDoritoPercentageOutput(double power) {
        return this.run(() -> io.setDoritoPercentageOutput(power));
    }

    public Command setSpinVoltageOut(double volts) {
        return this.run(() -> io.runSpinVolts(volts));
    }

    public Command setShooterIndexerPercentageOutput(double power) {
        return this.run(() -> io.setShooterIndexerPercentageOutput(power));
    }

    public Command setAllIndexer(double doritoPower, double shooterIndexerPower, double intakeIndexerPower) {
        return this.run(() -> {
            io.setDoritoPercentageOutput(doritoPower);
            io.setShooterIndexerPercentageOutput(shooterIndexerPower);
            io.setSpinPercentageOutput(intakeIndexerPower);
        });
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);

        // Log spin motor telemetry
        Logger.recordOutput("Indexer/Spin Current AMPs", inputs.spinCurrentAmps);
        Logger.recordOutput("Indexer/Spin Velocity", inputs.spinVelocityRPS);
        Logger.recordOutput("Indexer/Spin Voltage", inputs.spinVoltage);
        Logger.recordOutput("Indexer/Spin Power", inputs.spinPower);

        // Log dorito motor telemetry
        Logger.recordOutput("Indexer/Dorito Current AMPs", inputs.doritoCurrentAmps);
        Logger.recordOutput("Indexer/Dorito Velocity", inputs.doritoVelocityRPS);
        Logger.recordOutput("Indexer/Dorito Voltage", inputs.doritoVoltage);
        Logger.recordOutput("Indexer/Dorito Power", inputs.doritoPower);

        // Log shooter indexer telemetry
        Logger.recordOutput("Indexer/ShooterIndexer Current AMPs", inputs.shooterIndexerCurrentAmps);
        Logger.recordOutput("Indexer/ShooterIndexer Velocity", inputs.shooterIndexerVelocityRPS);
        Logger.recordOutput("Indexer/ShooterIndexer Voltage", inputs.shooterIndexerVoltage);
        Logger.recordOutput("Indexer/ShooterIndexer Power", inputs.shooterIndexerPower);
        
    }

}