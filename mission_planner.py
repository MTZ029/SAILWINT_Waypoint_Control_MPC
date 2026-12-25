"""Parameterized energy-aware planner for synthetic SAILWINT missions."""
from dataclasses import dataclass
import math
from predictive_wind_field import get_predicted_wind
from wind_model import calculate_apparent_wind, calculate_aerodynamic_force
from hydrodynamic_model import calculate_propulsion_requirement

SPEEDS = tuple(i / 10 for i in range(3, 31))

@dataclass(frozen=True)
class MissionConfig:
    start: tuple = (0.0, 0.0)
    goal: tuple = (4000.0, 3000.0)
    deadline: float = 7200.0
    battery_capacity: float = 1000.0
    grid_step: float = 500.0
    samples: int = 20
    max_thrust: float = 250.0
    efficiency: float = 0.524875
    auxiliary_power: float = 15.0
    mandatory_waypoints: tuple = ()

    def __post_init__(self):
        for p in (self.start, self.goal):
            if len(p) != 2 or not all(math.isfinite(v) for v in p):
                raise ValueError('Invalid mission coordinates')
        for v in (self.deadline, self.battery_capacity, self.grid_step,
                  self.max_thrust, self.efficiency):
            if not math.isfinite(v) or v <= 0:
                raise ValueError('Invalid mission parameter')
        if self.efficiency > 1 or not math.isfinite(self.auxiliary_power) or self.auxiliary_power < 0:
            raise ValueError('Invalid power parameters')
        if not isinstance(self.samples, int) or not 1 <= self.samples <= 200:
            raise ValueError('Invalid sample count')
        if math.dist(self.start, self.goal) > 10000:
            raise ValueError('Initial simulation supports distances up to 10 km')
                # Validate ordered mandatory waypoints.
        points = self.mandatory_waypoints or (self.goal,)

        for point in points:
            if len(point) != 2 or not all(
                math.isfinite(v) for v in point
            ):
                raise ValueError("Invalid mandatory waypoint")

        if points[-1] != self.goal:
            raise ValueError(
                "Last mandatory waypoint must equal goal"
            )

        route = (self.start,) + tuple(points)

        total_distance = sum(
            math.dist(a, b)
            for a, b in zip(route, route[1:])
        )

        if total_distance > 10000:
            raise ValueError(
                "Mission distance exceeds 10 km"
            )

        object.__setattr__(
            self,
            "mandatory_waypoints",
            tuple(points)
        )

class MissionPlanner:
    def __init__(self, config, wind=get_predicted_wind):
        self.config = config
        self.wind = wind
        self.waypoints = self.generate_waypoints()

    def generate_waypoints(self):
        c = self.config
        axes = []
        for a, b in zip(c.start, c.goal):
            lo, hi = sorted((a, b))
            n = math.ceil((hi-lo)/c.grid_step)
            if n > 100:
                raise ValueError('Grid too fine')
            axes.append([min(lo+i*c.grid_step, hi) for i in range(n+1)])
        if len(axes[0])*len(axes[1]) > 500:
            raise ValueError('Too many candidate waypoints')
        return tuple((x,y) for x in axes[0] for y in axes[1]
                     if (x,y) not in (c.start,c.goal))

    def evaluate_segment(self, start, end, speed, departure, deadline):
        c = self.config
        dx, dy = end[0]-start[0], end[1]-start[1]
        distance = math.hypot(dx,dy)
        if distance <= 0 or speed <= 0:
            return None
        duration = distance/speed
        arrival = departure+duration
        if arrival > deadline:
            return None
        heading = math.degrees(math.atan2(dx,dy)) % 360
        energy = max_thrust = max_wind = 0.0
        for i in range(c.samples):
            f = (i+0.5)/c.samples
            w = self.wind(start[0]+f*dx,start[1]+f*dy,departure+f*duration)
            a = calculate_apparent_wind(w['wind_speed_mps'],w['wind_direction_deg'],speed,heading)
            force = calculate_aerodynamic_force(a['apparent_speed'],a['relative_angle'])
            thrust = calculate_propulsion_requirement(speed,force['surge_force'])['required_thrust']
            if not math.isfinite(thrust) or not 0 <= thrust <= c.max_thrust:
                return None
            energy += (thrust*speed/c.efficiency+c.auxiliary_power)*duration/c.samples/3600
            max_thrust = max(max_thrust,thrust)
            max_wind = max(max_wind,w['wind_speed_mps'])
        return dict(start=start,end=end,speed=speed,distance=distance,heading=heading,
                    duration=duration,departure_time=departure,arrival_time=arrival,
                    energy_wh=energy,maximum_thrust=max_thrust,maximum_wind=max_wind)

    def solve(self, position, current_time, remaining_energy, previous_plan=None, deadline=None):
        c = self.config
        deadline = c.deadline if deadline is None else deadline
        if not all(math.isfinite(v) for v in (*position,current_time,remaining_energy,deadline)):
            raise ValueError('Nonfinite mission state')
        if current_time < 0 or not 0 <= remaining_energy <= c.battery_capacity or deadline > c.deadline:
            raise ValueError('Invalid mission state')
        if current_time > deadline:
            return None
        if math.dist(position,c.goal) <= 0.01:
            return dict(segments=[],energy_wh=0.0,arrival_time=current_time)
        if current_time+math.dist(position,c.goal)/max(SPEEDS)>deadline:
            return None
        best = None
        def consider(segments):
            nonlocal best
            if not segments or any(s is None for s in segments):
                return
            energy = sum(s['energy_wh'] for s in segments)
            if energy <= remaining_energy and (best is None or energy < best['energy_wh']):
                best = dict(segments=segments,energy_wh=energy,arrival_time=segments[-1]['arrival_time'])
        if previous_plan and previous_plan[-1]['end'] == c.goal:
            segments=[]
            p,t=position,current_time
            for old in previous_plan:
                if math.dist(p,old['end']) <= 0.01:
                    continue
                if old['speed'] not in SPEEDS:
                    break
                s=self.evaluate_segment(p,old['end'],old['speed'],t,deadline)
                if s is None:
                    break
                segments.append(s)
                p,t=s['end'],s['arrival_time']
            else:
                consider(segments)
        for u in SPEEDS:
            consider([self.evaluate_segment(position,c.goal,u,current_time,deadline)])
        points=list(self.waypoints)
        if previous_plan:
            points.extend(s['end'] for s in previous_plan if s['end'] != c.goal)
        for wp in dict.fromkeys(points):
            d1,d2=math.dist(position,wp),math.dist(wp,c.goal)
            if min(d1,d2)<=0.01 or current_time+(d1+d2)/max(SPEEDS)>deadline:
                continue
            for u in SPEEDS:
                if current_time+d1/u+d2/max(SPEEDS)>deadline:
                    continue
                first=self.evaluate_segment(position,wp,u,current_time,deadline)
                if first is None or first['energy_wh']>remaining_energy or (best and first['energy_wh']>=best['energy_wh']):
                    continue
                for v in SPEEDS:
                    second=self.evaluate_segment(wp,c.goal,v,first['arrival_time'],deadline)
                    consider([first,second])
        return best


def run_tests():
    for goal in [(4000.,3000.),(-1000.,1000.),(-1000.,-1000.),(1000.,-1000.),(0.,1000.)]:
        c=MissionConfig(goal=goal)
        planner=MissionPlanner(c)
        plan=planner.solve(c.start,0,c.battery_capacity)
        assert plan is not None, f'No feasible plan for {goal}'
        assert plan['segments'][0]['start']==c.start
        assert plan['segments'][-1]['end']==goal
        assert plan['arrival_time']<=c.deadline
        assert plan['energy_wh']<=c.battery_capacity
        for a,b in zip(plan['segments'],plan['segments'][1:]):
            assert a['end']==b['start'] and a['arrival_time']==b['departure_time']
        print(f'Goal {goal} | {len(planner.waypoints)} candidates | {plan["energy_wh"]:.4f} Wh | {plan["arrival_time"]/60:.3f} min | PASSED')
    p=MissionPlanner(MissionConfig(goal=(1000.,0.)))
    assert p.solve((0.,0.),0,1000,deadline=10) is None
    assert p.solve((0.,0.),0,0) is None
    assert p.solve((1000.,0.),0,1000)['segments']==[]
    plan=p.solve((200.,0.),600,900,deadline=6900)
    assert plan is not None and plan['segments'][0]['departure_time']==600 and plan['arrival_time']<=6900
    print('Deadline, battery, arrival and replanning tests: PASSED')
    print('ALL GENERALIZED PLANNER TESTS PASSED')

if __name__=='__main__':
    run_tests()
