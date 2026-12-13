"""Reusable Orange flight operations over an existing mission context."""


class FlightSkills:
    def __init__(self, context):
        self.ctx = context

    def takeoff(self, height, expected_map_z=None, **options):
        from .takeoff import takeoff
        drone = self.ctx.drone
        if expected_map_z is None:
            rotation, translation = drone.reference
            point = drone.pose()[0].copy()
            point[2] += height
            expected_map_z = float((rotation @ point + translation)[2])
        return takeoff(drone, height, expected_map_z, test_name=self.ctx.test_name,
                       guard=self.ctx.guard, **options)

    def land(self, **options):
        from .landing import land
        return land(self.ctx.drone, test_name=self.ctx.test_name, guard=self.ctx.guard, **options)

    def land_on_roof(self, roof_target, landing_yaw, *, check_parked, roof_map_z, before_descent=None):
        from .roof_landing import RoofLanding
        return RoofLanding(self.ctx, roof_target, landing_yaw, check_parked, roof_map_z, before_descent).run()
