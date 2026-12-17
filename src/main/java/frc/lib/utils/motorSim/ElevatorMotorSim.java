package frc.lib.utils.motorSim;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.motorConstants.ControlMethod;

public class ElevatorMotorSim implements BaseMotor {
    private final InterpolatingDoubleTreeMap metersToRotations;
    private final InterpolatingDoubleTreeMap rotationsToMeters;
    private final PIDController pidController;
    private final ElevatorSim motor;
    
    private ControlMethod controlMethod;
    private double appliedVolts;
    private double setpoint;
    private double radius;

    public ElevatorMotorSim(DCMotor gearbox, double gearing, double carriageMassKg, double drumRadiusMeters, double minHeightMeters, double maxHeightMeters, boolean simulateGravity, double startingHeightMeters, double minRotations, double maxRotations) {
        pidController = new PIDController(0,0,0);

        controlMethod = ControlMethod.VOLTAGE;

        motor = new ElevatorSim(
            gearbox, 
            gearing, 
            carriageMassKg, 
            drumRadiusMeters, 
            minHeightMeters, 
            maxHeightMeters, 
            simulateGravity, 
            startingHeightMeters
        );

        rotationsToMeters = new InterpolatingDoubleTreeMap();
        metersToRotations = new InterpolatingDoubleTreeMap();

        rotationsToMeters.put(minRotations, minHeightMeters); 
        rotationsToMeters.put(maxRotations, maxHeightMeters);
        
        metersToRotations.put(minHeightMeters, minRotations);
        metersToRotations.put(maxHeightMeters, maxRotations);

        radius = drumRadiusMeters;
        
    }
    
    public void setPosition(double position) {
        controlMethod = ControlMethod.POSITION;
        setpoint = rotationsToMeters.get(position) * 100;
        pidController.setSetpoint(setpoint);

    }

    public void setHeight(double height) {
        controlMethod = ControlMethod.POSITION;
        pidController.setSetpoint(height);

    }

    public void setPID(double kP, double kI, double kD) {
        pidController.setP(kP);
        pidController.setI(kI);
        pidController.setD(kD);
    }

    public boolean isAtSetPoint() {
        return pidController.atSetpoint();
    }

    public void setTolerance(double tolerance) {
        pidController.setTolerance(tolerance);
    }

    public double getSetPoint() {
        return metersToRotations.get(pidController.getSetpoint());
    }

    @Override
    public void setPercentageOutput(double power) {
        controlMethod = ControlMethod.PERCENTAGE_OUTPUT;
        appliedVolts = UnitsConversion.powerToVolts(power);
        motor.setInputVoltage(appliedVolts);
    }

    @Override
    public void setVoltageOutput(double volts) {
        controlMethod = ControlMethod.VOLTAGE;
        appliedVolts = volts;
        motor.setInputVoltage(volts);
    }

    @Override
    public double getAppliedVoltage() {
        return appliedVolts;
    }

    @Override
    public double getPosition() {
        return metersToRotations.get(motor.getPositionMeters());
    }

    public double getHeightCM() {
        return motor.getPositionMeters() * 100;
    }

    @Override
    public double getSupplyCurrentAmps() {
        return motor.getCurrentDrawAmps();
    }

    @Override
    public double getVelocity() {
        return UnitsConversion.metersPerSecondToRotationsPerSecond(motor.getVelocityMetersPerSecond(), radius);
    }

    @Override
    public void updateMotorOutputs(double updateTime) {
        // System.out.println(pidController.getSetpoint());
        motor.update(updateTime);
        if(controlMethod == ControlMethod.POSITION) {  
            appliedVolts = pidController.calculate(motor.getPositionMeters() * 100);
            motor.setInputVoltage(appliedVolts); 
        }
    }

}