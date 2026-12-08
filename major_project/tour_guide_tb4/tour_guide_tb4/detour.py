"""Route a tour leg through a measured opening using the same Nav2 action server."""

from tour_guide_tb4.tour_logic import ACTIVE, FAILED, SUCCEEDED


class DetourLeg:
    """Keep the exhibit as the leg destination across an intermediate Nav2 goal."""

    def __init__(self, runner, send_pose, log):
        """Use the tour's existing Nav2 client and leg timeout."""
        self.runner = runner
        self.send_pose = send_pose
        self.log = log
        self.destination = None
        self.via = False
        self.last_origin = None
        self.started = 0.0

    def start(self, pose, now):
        """Replace the entire leg, including any pending intermediate goal."""
        self.destination = pose
        self.started = now
        self.via = False
        self.last_origin = None
        self.send_pose(pose)

    def suggest(self, origin, waypoint, stamp, now):
        """Accept a fresh suggestion once per encounter and only on an active leg."""
        if (self.destination is None or self.via or self.runner.status != ACTIVE
                or stamp < self.started or not 0 <= now - stamp < 1.0):
            return
        if self.last_origin is not None and origin.distance_to(self.last_origin) < 0.55:
            return
        self.last_origin = origin
        self.via = True
        self.log(f'Planning through LiDAR opening at ({waypoint.x:.2f}, {waypoint.y:.2f})')
        self.send_pose(waypoint)

    def status(self, now):
        """Only the destination can complete the leg or start an exhibit presentation."""
        if self.via and self.runner.status in (SUCCEEDED, FAILED):
            outcome = 'reached' if self.runner.status == SUCCEEDED else 'unavailable'
            self.log(f'LiDAR waypoint {outcome}. Replanning to original tour destination.')
            self.via = False
            self.started = now
            self.send_pose(self.destination)
        return self.runner.status

    def cancel(self):
        """Drop both destinations when the operator or tour cancels this leg."""
        self.destination = None
        self.via = False
        self.runner.cancel()
