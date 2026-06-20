package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Arm;

public class WaveArmCommand extends Command {
    private final Arm arm;
    private final Timer timer = new Timer();

    // Wave range:
    // 95 ± 25 degrees = 70° to 120°
    private static final double CENTER_DEGREES = 95.0;
    private static final double AMPLITUDE_DEGREES = 25.0;

    // Higher number = slower/smoother wave
    private static final double WAVE_PERIOD_SECONDS = 3.0;

    public WaveArmCommand(Arm arm) {
        this.arm = arm;

        // Only require the arm so the driver can still drive.
        addRequirements(arm);
    }

    @Override
    public void initialize() {
        timer.restart();
    }

    @Override
    public void execute() {
        double time = timer.get();

        double wave =
            Math.sin((2.0 * Math.PI * time) / WAVE_PERIOD_SECONDS);

        double targetDegrees =
            CENTER_DEGREES + (AMPLITUDE_DEGREES * wave);

        targetDegrees = Math.max(
            Constants.Arm.ARM_MIN_DEGREES,
            Math.min(Constants.Arm.ARM_MAX_DEGREES, targetDegrees)
        );

        arm.moveToAngle(targetDegrees);
    }

    @Override
    public void end(boolean interrupted) {
        timer.stop();

        // Return to a controlled rest position when wave mode is toggled off.
        arm.moveToAngle(90.0);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}