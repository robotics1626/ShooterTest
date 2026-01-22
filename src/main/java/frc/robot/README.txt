This is code to explore closed loop velocity control of a flywheel shooter, using two motors, one on each
side of the shooter.

To use, bring up the driver station, and use the default dashboard, selecting the basic tab in the dashboard.
With the robot enabled, the top three boxes in the left-hand column are the target RPMs, the velocity P
factor, and the velocity D factor, in that order.  At the time of this writing, it is not expected that the
I factor will be required for this use-case.
The second button, "DB/Button 1", will run the shooter when pressed.
The left-hand column reports the measured speed, along with the P and D factors that are currently in
effect.

The primary value that sets the speed of the wheel is the feed-forward factor, which is approximately
1/maxRpm for the motor in question.  The actual value is set based on the theoretical free speed of the
Neo Vortex, as the denominator, and the numerator was adjusted iteratively to get the measured RPMs to
nearly match the goal RPMs.

The behavior when the shooter is set to a speed less than 100 rpm is that the shooter is taken out of
closed loop mode, and the output percentage is set to zero.  This is done to prevent the closed loop
processing from causing oscillation on spin-down.