"""Bridge the original FullRunner service wrappers without importing task scripts."""
from .landing import land
from .takeoff import takeoff


class FullFlightAdapter:
    def __init__(self, runner, clock, abort, precheck):
        self.runner = self.journal = runner
        self._clock, self.abort_error, self.landing_precheck = clock, abort, precheck
        self.s, self.fc = runner.s, runner.fc
        self.ground_z, self.reference, self.cfg = runner.ground_z, runner.reference, runner.cfg
        self._prepare_takeoff_srv = runner.prepare_takeoff
        self._set_mode_srv = runner.set_mode
        self._land_srv = runner.land_start
        self._takeoff_srv = runner.takeoff
        self.snapshot, self.warn = runner.snapshot, runner.warn
        self.land_timeout_reason = runner.land_timeout_reason

    @property
    def stage_deadline(self):
        return self.runner.stage_deadline

    @stage_deadline.setter
    def stage_deadline(self, value):
        self.runner.stage_deadline = value

    def set_phase(self, phase, **options):
        self.runner.phase(phase)

    def request_blocked(self, reason):
        raise self.abort_error(reason)

    def service_call(self, name, service, *, guard, **kwargs):
        # The legacy wrappers already apply their guard and bounded RPC logic.
        return service(**kwargs)

    def dispatch_takeoff(self, service, pre_check):
        return service()

    def takeoff(self):
        runner = self.runner
        takeoff(self, self.cfg['takeoff_height'], runner.expected_takeoff_map_z(),
                delay_s=runner.a.delay, min_odom_z=runner.takeoff_min_odom_z,
                guard=runner.guard, on_stable=runner.record_takeoff_stable)

    def reprepare(self, *, guard):
        self.runner.prepare_for_landing()

    def land(self):
        return land(self, guard=self.runner.guard)
