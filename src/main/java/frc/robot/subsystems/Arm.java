// ==========================================================
//  Arm.java
//  Hippo Arm Project — CANcoder-Based Closed-Loop Control
// ----------------------------------------------------------
//  Uses the CANcoder on the arm pivot shaft as feedback.
//  The TalonFX drives the Falcon 500 until the CANcoder
//  reports the desired arm angle.
// ==========================================================

package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Arm extends SubsystemBase {

    // ----------------------------------------------------------
    // Hardware
    // ----------------------------------------------------------
    private final TalonFX motor = new TalonFX(Constants.Arm.ARM_MOTOR_ID);
    private final CANcoder cancoder = new CANcoder(Constants.Arm.ARM_ENCODER_ID);

    // Control modes
    private final DutyCycleOut manualDuty = new DutyCycleOut(0.0);
    private final PositionDutyCycle positionRequest = new PositionDutyCycle(0.0);

    // ----------------------------------------------------------
    // Constructor
    // ----------------------------------------------------------
    public Arm() {

        // Reset TalonFX to factory defaults
        motor.getConfigurator().apply(new TalonFXConfiguration());

        // Configure TalonFX to use the CANcoder as remote feedback
        TalonFXConfiguration cfg = new TalonFXConfiguration();

        cfg.Feedback.FeedbackRemoteSensorID = Constants.Arm.ARM_ENCODER_ID;
        cfg.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        cfg.Feedback.SensorToMechanismRatio = 1.0;

        cfg.Slot0.kP = Constants.Arm.ARM_kP;
        cfg.Slot0.kI = Constants.Arm.ARM_kI;
        cfg.Slot0.kD = Constants.Arm.ARM_kD;

        // Falcon 500 current limits for safety during testing
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = 35.0;

        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.StatorCurrentLimit = 60.0;

        // Software limits based on CANcoder arm position.
        // These are in CANcoder rotations because the TalonFX is using the CANcoder
        // as the remote feedback sensor.
        //cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        //cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
        //    Constants.Arm.ARM_CANCODER_ABS_OFFSET + (Constants.Arm.ARM_MIN_DEGREES / 360.0);

        //cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        //cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
        //    Constants.Arm.ARM_CANCODER_ABS_OFFSET + (Constants.Arm.ARM_MAX_DEGREES / 360.0);

        cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;

        // Limit closed-loop output while testing
        cfg.MotorOutput.PeakForwardDutyCycle = Constants.Arm.ARM_MAX_PERCENT_OUTPUT;
        cfg.MotorOutput.PeakReverseDutyCycle = -Constants.Arm.ARM_MAX_PERCENT_OUTPUT;

        StatusCode sc = motor.getConfigurator().apply(cfg);
        if (!sc.isOK()) {
            System.out.println("[Arm] TalonFX config failed: " + sc.toString());
        }

        // Brake mode
        motor.setNeutralMode(NeutralModeValue.Brake);

        /*
         * IMPORTANT:
         *
         * The joystick felt correct before, but closed-loop position control
         * was driving away from the target. That means the TalonFX motor
         * output direction was opposite of what the CANcoder feedback expects.
         *
         * So we intentionally use the opposite motor inversion here.
         * Manual joystick output is flipped back in setPercent().
         */
        MotorOutputConfigs motorOutputConfigs = new MotorOutputConfigs();

        motorOutputConfigs.Inverted = Constants.Arm.ARM_MOTOR_INVERTED
            ? InvertedValue.CounterClockwise_Positive
            : InvertedValue.Clockwise_Positive;

        motorOutputConfigs.PeakForwardDutyCycle = Constants.Arm.ARM_MAX_PERCENT_OUTPUT;
        motorOutputConfigs.PeakReverseDutyCycle = -Constants.Arm.ARM_MAX_PERCENT_OUTPUT;

        StatusCode motorOutputStatus = motor.getConfigurator().apply(motorOutputConfigs);
        if (!motorOutputStatus.isOK()) {
            System.out.println("[Arm] Motor output config failed: " + motorOutputStatus.toString());
        }

        System.out.println("[Arm] Initialized using CANcoder feedback.");
    }

    // ----------------------------------------------------------
    // Manual open-loop control
    // ----------------------------------------------------------
    public void setPercent(double pct) {
        if (Math.abs(pct) < Constants.Arm.JOYSTICK_DEADBAND) {
            pct = 0.0;
        }

        pct = Math.max(-1.0, Math.min(1.0, pct));

        double currentAngle = getArmAngleDegrees();

        /*
        * Assumption:
        *   pct > 0 means operator is commanding the arm UP.
        *   pct < 0 means operator is commanding the arm DOWN.
        *
        * This should match your current joystick behavior.
        */

        boolean tryingToGoUp = pct > 0.0;
        boolean tryingToGoDown = pct < 0.0;

        if (tryingToGoUp && currentAngle >= Constants.Arm.ARM_MAX_DEGREES) {
            pct = 0.0;
        }

        if (tryingToGoDown && currentAngle <= Constants.Arm.ARM_MIN_DEGREES) {
            pct = 0.0;
        }

        // Keep this sign because this is the version where the joystick works.
        double output = -pct * Constants.Arm.ARM_MAX_PERCENT_OUTPUT;

        manualDuty.Output = output;
        motor.setControl(manualDuty);

        SmartDashboard.putNumber("Arm Manual Input", pct);
        SmartDashboard.putNumber("Arm Manual Output", output);
        SmartDashboard.putBoolean("Arm At Min Limit", currentAngle <= Constants.Arm.ARM_MIN_DEGREES);
        SmartDashboard.putBoolean("Arm At Max Limit", currentAngle >= Constants.Arm.ARM_MAX_DEGREES);
    }
    
    // ----------------------------------------------------------
    // Closed-loop position control
    // ----------------------------------------------------------
    /** Move the arm until the CANcoder measures the requested angle. */
    public void moveToAngle(double targetDegrees) {
        double clampedDegrees = Math.max(
            Constants.Arm.ARM_MIN_DEGREES,
            Math.min(Constants.Arm.ARM_MAX_DEGREES, targetDegrees)
        );

        double targetRotations =
            Constants.Arm.ARM_CANCODER_ABS_OFFSET - (clampedDegrees / 360.0);

        positionRequest.Position = targetRotations;
        motor.setControl(positionRequest);

        SmartDashboard.putNumber("Arm Target (rot)", targetRotations);
        SmartDashboard.putNumber("Arm Target (deg)", clampedDegrees);
    }

    // ----------------------------------------------------------
    // Helpers
    // ----------------------------------------------------------
    /** Return the current arm angle in degrees relative to horizontal. */
    public double getArmAngleDegrees() {
        double rotations = cancoder.getAbsolutePosition().getValueAsDouble();
        return (Constants.Arm.ARM_CANCODER_ABS_OFFSET - rotations) * 360.0;
    }

    /** Stop the motor immediately. */
    public void stop() {
        manualDuty.Output = 0.0;
        motor.setControl(manualDuty);
    }

    // ----------------------------------------------------------
    // Backward-compatibility aliases for older commands
    // ----------------------------------------------------------
    public void setTargetDegrees(double degrees) {
        moveToAngle(degrees);
    }

    public double getArmAngle() {
        return getArmAngleDegrees();
    }

    // ----------------------------------------------------------
    // Telemetry
    // ----------------------------------------------------------
    @Override
    public void periodic() {
        SmartDashboard.putNumber("Arm Angle (deg)", getArmAngleDegrees());
        SmartDashboard.putNumber("Arm CANcoder Rot", cancoder.getAbsolutePosition().getValueAsDouble());
        SmartDashboard.putNumber("Arm Motor Output %", motor.getDutyCycle().getValueAsDouble());
        SmartDashboard.putNumber("Arm Min Limit (deg)", Constants.Arm.ARM_MIN_DEGREES);
        SmartDashboard.putNumber("Arm Max Limit (deg)", Constants.Arm.ARM_MAX_DEGREES);
        SmartDashboard.putNumber("Arm Error (deg)",
            SmartDashboard.getNumber("Arm Target (deg)", 0.0) - getArmAngleDegrees());
    SmartDashboard.putNumber("Arm Min Limit (deg)", Constants.Arm.ARM_MIN_DEGREES);
    SmartDashboard.putNumber("Arm Max Limit (deg)", Constants.Arm.ARM_MAX_DEGREES);
    }

}