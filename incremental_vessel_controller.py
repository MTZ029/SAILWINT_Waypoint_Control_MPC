"""Incremental synthetic vessel simulation; single caller owns all state.
Planning is synchronous in this standalone stage, not a MAVLink event loop.
"""
import math
from mission_planner import MissionConfig, MissionPlanner
from vessel_dynamics import calculate_vessel_dynamics, update_velocity, RESISTANCE_COEFFICIENT
from speed_controller import PISpeedController
from navigation_controller import calculate_rudder, WAYPOINT_RADIUS
from energy_model import BatteryEnergyModel, calculate_electrical_power
from terminal_approach import calculate_approach_speed
from multi_waypoint_planner import MultiWaypointPlanner
from predictive_wind_field import get_predicted_wind

DT = 0.1
REPLAN_INTERVAL = 600.0
GOAL_RADIUS = 2.0
TURN_GAIN = 0.4

class IncrementalVesselController:
    def __init__(
    self,
    config,
    reserve=300.0,
    disturbed=False,
    wind=get_predicted_wind
):
        if not math.isfinite(reserve) or not 0 <= reserve < config.deadline:
            raise ValueError('Invalid reserve')
        self.config = config
        self.multi_waypoint = len(config.mandatory_waypoints) > 1
        self.waypoint_index = 0
        self.reached_waypoints = []
        if not callable(wind):
             raise ValueError("Wind provider must be callable")
        self.planner = (
            MultiWaypointPlanner(config, wind=wind)
            if self.multi_waypoint
            else MissionPlanner(config, wind=wind)
            )
        self.reserve = reserve
        self.disturbed = disturbed
        self.status = 'IDLE'
        self.position = config.start
        self.heading = 270.0
        self.velocity = self.time = self.distance = 0.0
        self.battery = BatteryEnergyModel(config.battery_capacity)
        self.pi = PISpeedController(max_thrust=config.max_thrust)
        self.segments = []
        self.solves = 0
        self.next_replan = 0.0
        self.reason = ''
        self.thrust = self.rudder = self.reference = 0.0
        self.reserve_released = False
        self.electrical_power = 0.0
        self.peak_electrical_power = 0.0
    def update_waypoint_progress(self):

        points = self.config.mandatory_waypoints

        while self.waypoint_index < len(points):

            target = points[self.waypoint_index]
            error = math.dist(self.position, target)

            if error > GOAL_RADIUS:
                break

            self.reached_waypoints.append({
                "index": self.waypoint_index,
                "position": target,
                "actual_position": self.position,
                "time_s": self.time,
                "energy_wh": self.battery.energy_consumed_wh,
                "error_m": error
            })

            self.waypoint_index += 1

            # Force replanning for the remaining mission.
            self.next_replan = self.time

        if self.waypoint_index == len(points):
            self.status = "SUCCESS"


    def start_mission(self):

        if self.status != "IDLE":
            raise RuntimeError(
                "Create a new controller for a new mission"
            )

        self.status = "RUNNING"

        self.update_waypoint_progress()

        if self.status == "RUNNING":
            self.replan()

        return self.get_state()

    def pause(self):
        if self.status == 'RUNNING': self.status = 'PAUSED'

    def resume(self):
        if self.status == 'PAUSED': self.status = 'RUNNING'

    def abort(self):
        if self.status in ('IDLE', 'RUNNING', 'PAUSED'):
            self.status = 'ABORTED'
            self.thrust = self.rudder = 0.0

    def fail(self, reason):
        self.status, self.reason = 'FAILED', reason
        self.thrust = self.rudder = 0.0

    def replan(self):

        if self.status != "RUNNING":
            return

        deadline = self.config.deadline

        if not self.reserve_released:
            deadline -= self.reserve

        def solve_remaining(limit):

            self.solves += 1

            if self.multi_waypoint:

                return self.planner.solve(
                    position=self.position,
                    current_time=self.time,
                    remaining_energy=(
                        self.battery.remaining_energy_wh
                    ),
                    waypoint_index=self.waypoint_index,
                    deadline=limit
                )

            return self.planner.solve(
                self.position,
                self.time,
                self.battery.remaining_energy_wh,
                self.segments,
                limit
            )

        plan = solve_remaining(deadline)

        if plan is None and deadline < self.config.deadline:

            self.reserve_released = True

            plan = solve_remaining(
                self.config.deadline
            )

        if not plan or not plan["segments"]:

            self.fail("No feasible remaining plan")
            return

        self.segments = list(plan["segments"])

        self.next_replan = (
            self.time + REPLAN_INTERVAL
        )

    def step(self):
        if self.status != 'RUNNING': return self.get_state()
        c = self.config
        if self.time >= c.deadline - 1e-8:
            self.fail('Deadline reached')
            return self.get_state()
        while self.segments:

            segment = self.segments[0]

            mandatory = segment.get(
                "mandatory_arrival",
                segment["end"] == c.goal
            )

            if mandatory:
                break

            if math.dist(
                self.position,
                segment["end"]
            ) > WAYPOINT_RADIUS:
                break

            self.segments.pop(0)
        if not self.segments or self.time >= self.next_replan - 1e-8:
            self.replan()
        if self.status != 'RUNNING': return self.get_state()
        dt = min(DT, c.deadline-self.time)
        target = self.segments[0]['end']
        desired = math.degrees(math.atan2(target[0]-self.position[0],target[1]-self.position[1])) % 360
        _, rudder = calculate_rudder(self.heading, desired)
        reference = self.segments[0]['speed']

        # Reduce speed during each mandatory waypoint approach.
        # Shared by conventional, optimized direct and MPC.
        if self.segments[0].get(
            "mandatory_arrival",
            target == c.goal
        ):

            remaining_distance = math.dist(
                self.position,
                target
            )

            reference = calculate_approach_speed(
                planned_speed=reference,
                remaining_distance=remaining_distance
            )
        thrust = self.pi.update(reference,self.velocity,dt)['thrust']
        wind = self.planner.wind(*self.position,self.time)
        resistance = RESISTANCE_COEFFICIENT
        if self.disturbed and 1800 <= self.time < 2400: resistance /= 0.8**2
        d = calculate_vessel_dynamics(self.velocity,self.heading,thrust,wind['wind_speed_mps'],wind['wind_direction_deg'],resistance_coefficient=resistance)
        velocity = update_velocity(self.velocity,d['acceleration'],dt)
        heading = (self.heading+TURN_GAIN*rudder*dt)%360
        mean_u = (self.velocity+velocity)/2
        mean_h = math.radians(self.heading+TURN_GAIN*rudder*dt/2)
        power = calculate_electrical_power(thrust,mean_u,efficiency=c.efficiency,auxiliary_power=c.auxiliary_power)['electrical_power']
        if not all(map(math.isfinite,(velocity,heading,power,thrust,rudder))):
            self.fail('Nonfinite dynamics'); return self.get_state()
        if power*dt/3600 >= self.battery.remaining_energy_wh:
            self.fail('Insufficient battery'); return self.get_state()
        self.battery.update(power,dt)

        self.electrical_power = power
        self.peak_electrical_power = max(
            self.peak_electrical_power,
            power
        )
        self.position = (self.position[0]+mean_u*math.sin(mean_h)*dt,self.position[1]+mean_u*math.cos(mean_h)*dt)
        self.distance += abs(mean_u)*dt
        self.time = round(self.time+dt,9)
        self.velocity,self.heading = velocity,heading
        self.thrust,self.rudder,self.reference = thrust,rudder,reference
        self.update_waypoint_progress()

        if (
            self.status == "RUNNING"
            and self.time >= c.deadline - 1e-8
        ):
            self.fail("Deadline reached")
        return self.get_state()


    def get_state(self):
        return dict(
            status=self.status,
            reason=self.reason,
            position=self.position,
            time_s=self.time,
            heading=self.heading,
            velocity=self.velocity,
            reference_speed=self.reference,
            thrust=self.thrust,
            rudder=self.rudder,
            electrical_power_w=self.electrical_power,
            peak_electrical_power_w=self.peak_electrical_power,
            soc=self.battery.soc,
            energy_wh=self.battery.energy_consumed_wh,
            distance_m=self.distance,
            goal_error_m=math.dist(
                self.position,
                self.config.goal
            ),
            solves=self.solves,
            reserve_released=self.reserve_released,
            waypoint_index=self.waypoint_index,
            waypoint_count=len(self.config.mandatory_waypoints),
            reached_waypoints=tuple(
                dict(item) for item in self.reached_waypoints
            ),
            targets=tuple(
                s['end'] for s in self.segments
            )
        )



def run_tests():
    c=IncrementalVesselController(MissionConfig(goal=(0.,1000.)))
    c.start_mission()
    assert c.status=='RUNNING'
    for _ in range(100): c.step()
    assert abs(c.time-10)<1e-7
    c.pause(); before=c.get_state()
    for _ in range(100): assert c.step()==before
    print('Pause and frozen simulation state: PASSED')
    c.resume(); c.step(); assert c.time>before['time_s']
    print('Resume: PASSED')
    while c.status=='RUNNING':
        s=c.step()
        assert 0<=s['thrust']<=c.config.max_thrust and abs(s['rudder'])<=15
    print(c.get_state())
    assert c.status=='SUCCESS' and c.time<=c.config.deadline and c.solves>=2
    print('Complete mission and repeated replanning: PASSED')
    a=IncrementalVesselController(MissionConfig(goal=(100.,0.)))
    a.start_mission(); a.abort(); before=a.get_state(); assert a.step()==before and a.status=='ABORTED'
    print('Abort: PASSED')
    b=IncrementalVesselController(MissionConfig(goal=(1000.,0.),deadline=10),reserve=0)
    b.start_mission(); assert b.status=='FAILED'
    print('Infeasible mission: PASSED')
    print('ALL INCREMENTAL CONTROLLER TESTS PASSED')

if __name__=='__main__': run_tests()
