package frc.robot.subsystems.Indexer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.IndexerConstants;
import frc.lib.utils.MotorUtils.UnitsConversion;

public class IndexerIOTalonFX implements IndexerIO {
    private final TalonFX shooterIndexer;
    private final TalonFX doritoMotor;
    private final TalonFX spinMotor;

    private final StatusSignal<AngularVelocity> spinVelocityRPS;
    private final StatusSignal<Current> spinCurrentAmps;
    private final StatusSignal<Voltage> spinVoltage;

    private final StatusSignal<AngularVelocity> doritoVelocityRPS;
    private final StatusSignal<Current> doritoCurrentAmps;
    private final StatusSignal<Voltage> doritoVoltage;

    private final StatusSignal<AngularVelocity> shooterIndexerVelocityRPS;
    private final StatusSignal<Current> shooterIndexerCurrentAmps;
    private final StatusSignal<Voltage> shooterIndexerVoltage;

    private final DutyCycleOut spinPowerRequest;
    private final VoltageOut spinVoltsRequest;

    private final TalonFXConfiguration configDorito;
    private final TalonFXConfiguration configShooter;
    private final TalonFXConfiguration configSpin;

    private final DutyCycleOut shooterIndexerPowerRequest;
    private final VoltageOut shooterIndexerVoltsRequest;

    private final DutyCycleOut doritoPowerRequest;
    private final VoltageOut doritoVoltsRequest;

    public IndexerIOTalonFX() {
        shooterIndexer = new TalonFX(IndexerConstants.SHOOTER_INDEXER_ID);
        doritoMotor = new TalonFX(IndexerConstants.DORITO_MOTOR_ID);
        spinMotor = new TalonFX(IndexerConstants.SPIN_MOTOR_ID);

        spinPowerRequest = new DutyCycleOut(0);
        spinVoltsRequest = new VoltageOut(0);

        doritoPowerRequest = new DutyCycleOut(0);
        doritoVoltsRequest = new VoltageOut(0);

        shooterIndexerPowerRequest = new DutyCycleOut(0);
        shooterIndexerVoltsRequest = new VoltageOut(0);

        spinCurrentAmps = spinMotor.getSupplyCurrent();
        spinVoltage = spinMotor.getMotorVoltage();
        spinVelocityRPS = spinMotor.getVelocity();

        doritoCurrentAmps = doritoMotor.getSupplyCurrent();
        doritoVoltage = doritoMotor.getMotorVoltage();
        doritoVelocityRPS = doritoMotor.getVelocity();

        shooterIndexerCurrentAmps = shooterIndexer.getSupplyCurrent();
        shooterIndexerVoltage = shooterIndexer.getMotorVoltage();
        shooterIndexerVelocityRPS = shooterIndexer.getVelocity();

        CurrentLimitsConfigs currentLimitsConfigDorito = new CurrentLimitsConfigs();
        currentLimitsConfigDorito.StatorCurrentLimit = IndexerConstants.STATOR_CURRENT_LIMIT_DORITO;
        currentLimitsConfigDorito.SupplyCurrentLimit = IndexerConstants.SUPPLY_CURRENT_LIMIT_DORITO;
        currentLimitsConfigDorito.SupplyCurrentLowerLimit = IndexerConstants.SUPPLY_CURRENT_LOWER_LIMIT_DORITO;
        
        CurrentLimitsConfigs currentLimitsConfigShooter = new CurrentLimitsConfigs();
        currentLimitsConfigShooter.StatorCurrentLimit = IndexerConstants.STATOR_CURRENT_LIMIT_SHOOTER;
        currentLimitsConfigShooter.SupplyCurrentLimit = IndexerConstants.SUPPLY_CURRENT_LIMIT_SHOOTER;
        currentLimitsConfigShooter.SupplyCurrentLowerLimit = IndexerConstants.SUPPLY_CURRENT_LOWER_LIMIT_SHOOTER; 

        CurrentLimitsConfigs currentLimitsConfigSpin = new CurrentLimitsConfigs();
        currentLimitsConfigSpin.StatorCurrentLimit = IndexerConstants.STATOR_CURRENT_LIMIT_SPIN;
        currentLimitsConfigSpin.SupplyCurrentLimit = IndexerConstants.SUPPLY_CURRENT_LIMIT_SPIN;
        currentLimitsConfigSpin.SupplyCurrentLowerLimit = IndexerConstants.SUPPLY_CURRENT_LOWER_LIMIT_SPIN; 

        MotorOutputConfigs coastConfig = new MotorOutputConfigs();
        coastConfig.NeutralMode = NeutralModeValue.Coast;

        MotorOutputConfigs brakeConfig = new MotorOutputConfigs();
        brakeConfig.NeutralMode = NeutralModeValue.Brake;

        configDorito = new TalonFXConfiguration()
            .withCurrentLimits(currentLimitsConfigDorito)
            .withMotorOutput(coastConfig);

        configShooter = new TalonFXConfiguration()
            .withCurrentLimits(currentLimitsConfigShooter)
            .withMotorOutput(brakeConfig);

        configSpin = new TalonFXConfiguration()
            .withCurrentLimits(currentLimitsConfigSpin)
            .withMotorOutput(coastConfig);

        shooterIndexer.getConfigurator().apply(configShooter);
        doritoMotor.getConfigurator().apply(configDorito);
        spinMotor.getConfigurator().apply(configSpin);

    }
    
    @Override
    public void setSpinPercentageOutput(double power) {
        spinMotor.setControl(spinPowerRequest.withOutput(power));
    }

    @Override
    public void setDoritoPercentageOutput(double power) {
        doritoMotor.setControl(doritoPowerRequest.withOutput(power));

    }

    @Override
    public void runSpinVolts(double volts) {
        spinMotor.setControl(spinVoltsRequest.withOutput(volts));

    }
    
    @Override
    public void runDoritoVolts(double volts) {
        doritoMotor.setControl(doritoVoltsRequest.withOutput(volts));

    }
 
    @Override
    public void setShooterIndexerPercentageOutput(double power) {
        shooterIndexer.setControl(shooterIndexerPowerRequest.withOutput(power));

    }

    @Override
    public void runShooterIndexerVolts(double volts) {
        shooterIndexer.setControl(shooterIndexerVoltsRequest.withOutput(volts));

    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        inputs.isSpinMotorConnected = 
            BaseStatusSignal.refreshAll(
                spinVelocityRPS,
                spinCurrentAmps,
                spinVoltage
            ).isOK();
        
        inputs.spinPower = UnitsConversion.voltsToPower(spinVoltage.getValueAsDouble());
        inputs.spinCurrentAmps = spinCurrentAmps.getValueAsDouble();
        inputs.spinVelocityRPS = spinVelocityRPS.getValueAsDouble();
        inputs.spinVoltage = spinVoltage.getValueAsDouble();

        inputs.isDoritoMotorConnected = 
            BaseStatusSignal.refreshAll(
                doritoVelocityRPS,
                doritoCurrentAmps,
                doritoVoltage
            ).isOK();

        inputs.doritoPower = UnitsConversion.voltsToPower(doritoVoltage.getValueAsDouble());
        inputs.doritoCurrentAmps = doritoCurrentAmps.getValueAsDouble();
        inputs.doritoVelocityRPS = doritoVelocityRPS.getValueAsDouble();
        inputs.doritoVoltage = doritoVoltage.getValueAsDouble();

        inputs.isShooterIndexerConnected = 
            BaseStatusSignal.refreshAll(
                shooterIndexerVelocityRPS,
                shooterIndexerCurrentAmps,
                shooterIndexerVoltage
            ).isOK();

        inputs.shooterIndexerPower = UnitsConversion.voltsToPower(shooterIndexerVoltage.getValueAsDouble());
        inputs.shooterIndexerCurrentAmps = shooterIndexerCurrentAmps.getValueAsDouble();
        inputs.shooterIndexerVelocityRPS = shooterIndexerVelocityRPS.getValueAsDouble();
        inputs.shooterIndexerVoltage = shooterIndexerVoltage.getValueAsDouble();
        
    }

}