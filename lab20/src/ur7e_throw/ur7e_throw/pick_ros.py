"""ROS runner for pick_throw: fitted_throw's runner with a ball pick between the start pose and the swing.

    tuck -> start pose (the checked route, as fitted_throw)
    start -> above the pick -> down -> grip -> up -> start      (pick_route.pick_moves)
    swing (jaws open at the release point)
    prompt: p pick the next ball and throw again / s start pose / t tuck / q stay
"""
from .fitted_ros import FittedRunner
from .fitted_trajectory import ConfigError
from .fitted_transit import back_to_start, return_moves, route_from_pose
from .grip import GripperConfig, grip_target_count
from .hande import GripperError
from .pick_route import pick_moves


class PickThrowRunner(FittedRunner):
    def __init__(self, plan, settings, speed=None, gripper=None, no_ball=False, transit_speed=None, pick=None):
        super().__init__(plan, settings, speed, gripper, no_ball, transit_speed)
        if pick is None:
            raise ConfigError('pick_throw needs a pick pose')
        self.pick = pick
        self.again = False

    def execute(self):
        # Fresh release bookkeeping for every throw of this run (the node is reused by 'p').
        self.released, self.marker_logged, self.phase, self.fault = False, False, None, None
        self.feedback_at, self.trigger = None, None
        super().execute()

    def load_gripper(self):
        """Called by FittedRunner.execute at the checked start pose, just before the swing."""
        if self.gripper is None:
            raise ConfigError('pick_throw needs the gripper (gripper: enabled in the config)')
        gc = GripperConfig(**self.settings['gripper'])
        down, up = pick_moves(self.plan.q[0], self.pick, self.settings)
        swing_speed = self.requested_speed
        route_speed = self.transit_speed if self.transit_speed is not None else swing_speed
        self.use_speed(route_speed)
        try:
            self.gripper.open(gc)
        except (GripperError, OSError) as exc:
            raise ConfigError(f'Gripper error: {exc}') from exc
        self.run_moves(down, 'To the ball pick pose (jaws open)')
        self.grasp(gc, up)
        self.run_moves(up, 'Back to the throw start pose with the ball')
        self.use_speed(swing_speed)
        self.refresh_state()

    def grasp(self, gc, up):
        try:
            if self.no_ball:
                input('\nAt the pick pose with NO ball (--no-ball). Press ENTER to close the jaws empty '
                      '(Ctrl+C to cancel): ')
                self.gripper.move(grip_target_count(gc), gc.speed, gc.force)
                return
            while True:
                input(f'\nAt the pick pose. Check the {gc.ball_diameter_mm:g} mm object sits between the open jaws, '
                      'then press ENTER to grip it (Ctrl+C to cancel): ')
                accepted, _, reason = self.gripper.grip_ball(gc)
                if accepted:
                    self.get_logger().info(f'Grip accepted: {reason}')
                    return
                answer = input(f'Grip rejected ({reason}); the jaws reopened. Press ENTER to try again, '
                               'or type q to lift and go back to the start pose without throwing: ')
                if answer.strip().lower() == 'q':
                    self.run_moves(up, 'Back to the throw start pose without a ball')
                    raise ConfigError('No ball gripped; the swing was not played')
        except (GripperError, OSError) as exc:
            raise ConfigError(f'Gripper error: {exc}') from exc

    def return_to_tuck(self):
        """After the swing: pick the next ball (and throw again), start pose, tuck, or stay."""
        transit = self.settings['transit']
        back, problems, _ = back_to_start(self.plan, self.settings)
        if problems:
            print(f"\nMoving back to the start pose is not offered ({'; '.join(problems)}), so neither is "
                  'picking another ball.')
            answer = input('Throw finished. Press ENTER to return to tuck by the safe route, or type q to stay here: ')
            choice = 'q' if answer.strip().lower() == 'q' else 't'
        else:
            answer = input('\nThrow finished. Type p to pick the next ball and throw again, '
                           'press ENTER to go to the start pose, t to return to tuck, or q to stay here: ')
            choice = {'p': 'p', 't': 't', 'q': 'q'}.get(answer.strip().lower(), 's')
        if choice == 'q':
            return
        self.refresh_state()
        if choice in ('s', 'p'):
            self.run_moves([back], 'Back to the start pose')
            if choice == 'p':
                self.again = True  # run() plays the pick and the swing again from here
            else:
                print('\nAt the start pose. Run the same command again to pick and throw from here.')
            return
        self.run_moves(return_moves(self.plan.state(self.plan.duration)[0], transit), 'Safe return to tuck')


class AimedPickRunner(PickThrowRunner):
    """aruco_throw: like pick_throw, but may also start from wherever the ArUco scan left the arm."""

    def approach(self):
        try:
            super().approach()      # near the start, at the last throw's end, or at tuck: as before
            return
        except ConfigError as exc:
            if 'tuck' not in str(exc):
                raise
        self.refresh_state()
        moves = route_from_pose(self.positions, self.plan.q[0], self.settings)
        self.run_moves(moves, 'Checked route from the current pose (where the ArUco scan left the arm)')
