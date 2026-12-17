package frc.robot.subsystems.Indexer;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.MotorSim;
import frc.robot.Constants.IOConstants;
import frc.robot.Constants.IndexerConstants;

public class IndexerIOSim implements IndexerIO {
    private final MotorSim shooterIndexerMotor;
    private final MotorSim spinMotor;
    private final MotorSim doritoMotor;
 
    public IndexerIOSim() {
        spinMotor = new MotorSim(
            DCMotor.getFalcon500Foc(IndexerConstants.Sim.SPIN_NUM_OF_MOTORS),
            IndexerConstants.Sim.SPIN_GEARING,
            IndexerConstants.Sim.SPIN_JKG,
            IndexerConstants.Sim.SPIN_STD_DEV_POSITION,
            IndexerConstants.Sim.SPIN_STD_DEV
        );

        doritoMotor = new MotorSim(
            DCMotor.getFalcon500Foc(IndexerConstants.Sim.DORITO_NUM_OF_MOTORS),
            IndexerConstants.Sim.DORITO_GEARING,
            IndexerConstants.Sim.DORITO_JKG,
            IndexerConstants.Sim.DORITO_STD_DEV_POSITION,
            IndexerConstants.Sim.DORITO_STD_DEV
        );

            shooterIndexerMotor = new MotorSim( //!Change constants
            DCMotor.getFalcon500Foc(IndexerConstants.Sim.DORITO_NUM_OF_MOTORS),
            IndexerConstants.Sim.DORITO_GEARING,
            IndexerConstants.Sim.DORITO_JKG,
            IndexerConstants.Sim.DORITO_STD_DEV_POSITION,
            IndexerConstants.Sim.DORITO_STD_DEV
        );

    }

    @Override
    public void setSpinPercentageOutput(double power) {
        spinMotor.setPercentageOutput(power);
    }

    @Override
    public void setDoritoPercentageOutput(double power) {
        doritoMotor.setPercentageOutput(power);
    }

    @Override
    public void runSpinVolts(double volts) {
        spinMotor.setVoltageOutput(volts);

    }

    @Override
    public void runDoritoVolts(double volts) {
        doritoMotor.setVoltageOutput(volts);

    }

    @Override
    public void setShooterIndexerPercentageOutput(double power) {
        shooterIndexerMotor.setPercentageOutput(power);
        
    }

    @Override
    public void runShooterIndexerVolts(double volts) {
        shooterIndexerMotor.setVoltageOutput(volts);

    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        spinMotor.updateMotorOutputs(IOConstants.TIME_UPDATE);
        doritoMotor.updateMotorOutputs(IOConstants.TIME_UPDATE);
        shooterIndexerMotor.updateMotorOutputs(IOConstants.TIME_UPDATE);

        inputs.isSpinMotorConnected = true;
        inputs.isDoritoMotorConnected = true;
        inputs.isShooterIndexerConnected = true;

        inputs.spinPower = UnitsConversion.voltsToPower(spinMotor.getAppliedVoltage());
        inputs.spinCurrentAmps = spinMotor.getAppliedVoltage();
        inputs.spinVoltage = spinMotor.getAppliedVoltage();
        inputs.spinVelocityRPS = spinMotor.getVelocity();

        inputs.doritoPower = UnitsConversion.voltsToPower(doritoMotor.getAppliedVoltage());
        inputs.doritoCurrentAmps = doritoMotor.getAppliedVoltage();
        inputs.doritoVoltage = doritoMotor.getAppliedVoltage();
        inputs.doritoVelocityRPS = doritoMotor.getVelocity();

        inputs.shooterIndexerPower = UnitsConversion.voltsToPower(shooterIndexerMotor.getAppliedVoltage());
        inputs.shooterIndexerCurrentAmps = shooterIndexerMotor.getAppliedVoltage();
        inputs.shooterIndexerVoltage = shooterIndexerMotor.getAppliedVoltage();
        inputs.shooterIndexerVelocityRPS = shooterIndexerMotor.getVelocity();

   }

}