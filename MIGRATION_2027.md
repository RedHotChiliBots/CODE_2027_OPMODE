# 2027 Migration Notes

The project builds with the 2027 libraries: `./gradlew build` passes on WPILib's JDK 25. There are no tests, and the code has not yet been run on a robot or in simulation.

## Building

Gradle has to run with WPILib's bundled JDK 25. An older system Java fails with `invalid source release: 25`.

```bash
JAVA_HOME=~/wpilib/2027_alpha7/jdk ./gradlew build
```

VS Code with the WPILib extension uses this JDK automatically.

## Simulation on Linux (GNOME / Wayland)

If the Sim GUI window opens without a title bar and can't be moved or resized, install the libdecor Cairo plugin, then restart the simulation:

```bash
sudo apt install libdecor-0-plugin-1-cairo
```

The 2027 Sim GUI uses SDL3, which draws its own title bar on Wayland through libdecor. The GTK plugin that Ubuntu installs by default doesn't work in the simulator, and without a fallback plugin the window gets no title bar. If installing the plugin doesn't help, run the simulator through X11 instead: `SDL_VIDEO_DRIVER=x11 ./gradlew simulateJava`. To move the window in the meantime, hold Super and drag it.

## Vendordeps

| File | Version | Notes |
|---|---|---|
| `CommandsV2.json` | 1.0.0 | Ships with WPILib |
| `REVLib.json` | 2027.0.0-alpha-9 | From `https://software-metadata.revrobotics.com/REVLib-2027.json` |
| `StudicaLib.json` | 2027.0.0-alpha-1 | NavX; from `https://dev.studica.com/maven/release/2027/json/StudicaLib.json` |

All three target `wpilibYear` `2027_alpha7`.

## Code changes

- **NavX:** `AHRS` is now the 2027 `Navx` class in `Chassis.java`. The old MXP/SPI connection no longer exists, because SystemCore has no MXP port. The code uses `Navx.usb(100)`; the comment next to it shows the CAN version (`new Navx(canId, CANIdConstants.kCanBus, 100)`) if the NavX3 is on CAN. Compass heading, fused heading, angle adjustment and board-level yaw reset no longer exist and were removed. Nothing else called them.
- **Dashboard:** Shuffleboard and SmartDashboard were removed from WPILib, so the values now go through `Telemetry.log(...)` under `Chassis/...` and `pose/...`. A `Chassis/NavxConnected` value was added.
- **CAN bus:** the Sparks and PDH now need a CAN port. `CANIdConstants.kCanBus = CAN_S0` was added in `Constants.java`.
- **Swerve modules:** REVLib 2027 removed encoder conversion factors, so the Sparks now work in raw motor RPM and encoder rotations. `Configs.java` now holds the conversion factors, and `MAXSwerveModule.java` converts to and from meters and radians in Java. The PID gains were rescaled so they behave the same in the new units.
- **Auto:** `SwerveControllerCommand` and `HolonomicDriveController` are gone from WPILib. `followTrajectory()` in `RobotContainer.java` replaces them and works the same way: it follows the path's speed, corrects x/y position error with PID, and turns toward the final heading. The unused `Chassis.holonomicController` was deleted.
- **Renames:** `SwerveModuleState` → `SwerveModuleVelocity`, `kZero` → `ZERO`, and the trajectory generator is now `DrivetrainSplineTrajectoryGenerator`.

In 2027, `optimize()` and `desaturateWheelVelocities()` return a new result instead of changing their input. Ported as-is, the old code would ignore the return value and silently skip both steps, so the code now uses the returned results.

## Check on the robot before driving

1. **Drive feedforward:** the old value used `kDriveWheelFreeSpeedRps`, which is set to 6784, the motor's free speed in RPM, not wheel speed. That made the feedforward almost zero. It is now set to what it was meant to be: 12 V at the Vortex free speed. Expect the drive to track speed noticeably more strongly than before, and lower it if it's too aggressive.
2. **Gyro direction:** field-relative driving now uses `getRotation2d()` (counterclockwise positive) instead of `-getAngle()`. Studica doesn't document the sign. Spin the robot by hand and confirm `Chassis/Rotation2d` increases when it turns counterclockwise. Do the same for `getTurnRate()`.
3. **PID output units:** the port assumes REVLib 2027 PID output is still duty cycle, as in 2026, with feedforward in volts. The REV docs don't say. If the modules feel soft or twitchy, retune the gains.
