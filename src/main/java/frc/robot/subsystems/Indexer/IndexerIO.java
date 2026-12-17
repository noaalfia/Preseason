package frc.robot.subsystems.Indexer;

import org.littletonrobotics.junction.AutoLog;

public interface IndexerIO {

    @AutoLog
    public class IndexerIOInputs {
        public boolean isSpinMotorConnected = false;
        public boolean isDoritoMotorConnected = false;
        public boolean isShooterIndexerConnected = false;

        public double spinVelocityRPS = 0;
        public double spinCurrentAmps = 0;
        public double spinVoltage = 0;
        public double spinPower = 0;

        public double doritoVelocityRPS = 0;
        public double doritoCurrentAmps = 0;
        public double doritoVoltage = 0;
        public double doritoPower = 0;

        public double shooterIndexerVelocityRPS = 0;
        public double shooterIndexerCurrentAmps = 0;
        public double shooterIndexerVoltage = 0;
        public double shooterIndexerPower = 0;

    }

    public void setShooterIndexerPercentageOutput(double power);
    
    public void setDoritoPercentageOutput(double power);
    
    public void setSpinPercentageOutput(double power);
    
    public void runShooterIndexerVolts(double volts);
    
    public void runDoritoVolts(double volts);
    
    public void runSpinVolts(double volts);
    
    public void updateInputs(IndexerIOInputs inputs);

}