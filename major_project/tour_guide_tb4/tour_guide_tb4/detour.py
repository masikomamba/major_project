"""Route a tour leg through a measured opening using the same Nav2 action server."""

from tour_guide_tb4.tour_logic import ACTIVE, FAILED, SUCCEEDED


class DetourLeg:
    """Keep the exhibit as the leg destination across an intermediate Nav2 goal."""

    def __init__(self, runner, send_pose, log, now, send_backup):
        """Use the tour's existing Nav2 client and leg timeout."""
        self.runner = runner
        self.send_pose = send_pose
        self.log = log
        self.now = now
        self.send_backup = send_backup
        self.backing = False
        self.contact = 0
        self.handled_contact = 0
        self.contact_time = 0.0
        self.destination = None
        self.via = None
        self.last_origin = None
        self.started = 0.0

    def start(self, pose, now):
        """Replace the entire leg, including any pending intermediate goal."""
        self.destination = pose
        self.started = now
        self.backing = False
        self.via = None
        self.last_origin = None
        self.send_pose(pose)

    def suggest(self, origin, waypoint, stamp, now):
        """Accept a fresh suggestion once per encounter and only on an active leg."""
        if (self.destination is None or self.via or self.backing or self.runner.interrupting
                or self.runner.status != ACTIVE
                or stamp < self.started or not 0 <= now - stamp < 1.0):
            return
        if self.last_origin is not None and origin.distance_to(self.last_origin) < 0.55:
            return
        self.last_origin = origin
        self.via = waypoint
        self.log(f'Planning through LiDAR opening at ({waypoint.x:.2f}, {waypoint.y:.2f})')
        self.send_pose(waypoint)

    def contact_report(self, stamp_ns):
        """Request one interruption for a sustained eligible bump during this leg."""
        self.contact = stamp_ns
        self.contact_time = self.now()
        if (not stamp_ns or stamp_ns == self.handled_contact or self.backing
                or self.destination is None or self.runner.status != ACTIVE
                or not self.started <= stamp_ns * 1e-9 <= self.contact_time):
            return
        if self.runner.interrupt(self._after_contact_stop):
            self.handled_contact = stamp_ns
            self.log('Sustained bumper contact. Stopping navigation for a checked backup.')

    def _after_contact_stop(self):
        """Recheck contact after Nav2 has actually stopped its previous action."""
        target = self.via or self.destination
        if target is None:
            return
        if self.contact == self.handled_contact and 0 <= self.now() - self.contact_time < 0.5:
            self.backing = True
            self.log('Requesting Nav2 bumper backup.')
            self.send_backup(target)
        else:
            self.send_pose(target)

    def status(self, now):
        """Only the destination can complete the leg or start an exhibit presentation."""
        if self.backing and self.runner.status in (SUCCEEDED, FAILED):
            self.backing = False
            self.log(f'Nav2 bumper backup {self.runner.status}. Replanning to the tour target.')
            self.send_pose(self.via or self.destination)
            return self.runner.status
        if self.via and self.runner.status in (SUCCEEDED, FAILED):
            outcome = 'reached' if self.runner.status == SUCCEEDED else 'unavailable'
            self.log(f'LiDAR waypoint {outcome}. Replanning to original tour destination.')
            self.via = None
            self.started = now
            self.send_pose(self.destination)
        return self.runner.status

    def cancel(self):
        """Drop both destinations when the operator or tour cancels this leg."""
        self.destination = None
        self.backing = False
        self.via = None
        self.runner.cancel()
