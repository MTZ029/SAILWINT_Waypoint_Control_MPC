"""Simulation-only fixed-trim surge PI and heading PD regulator."""
import math
from dataclasses import replace
from coupled_vessel_model_advanced import CoupledVessel, VesselState
from propeller_model_cached import calculate_propeller
from propeller_model_advanced import solve_propeller_rpm, calculate_maximum_rpm as _maximum_rpm, PARAMETERS
from functools import partial
calculate_maximum_rpm = partial(_maximum_rpm, parameters=PARAMETERS)
from steady_state_optimizer_advanced import optimize_trim


def heading_error(reference, actual):
    return math.radians((reference-actual+180)%360-180)


def allocate_thrust(total, moment, b, limit, weight=1.0):
    """Exact box-constrained quadratic allocation; moment normalized by arm."""
    if not all(math.isfinite(x) for x in (total,moment,b,limit,weight)) or b<=0 or limit<0 or weight<=0:
        raise ValueError('Invalid allocation inputs')
    d=moment/b
    clip=lambda x: max(0.,min(limit,x))
    candidates=[]
    l,r=(total+d)/2,(total-d)/2
    if 0<=l<=limit and 0<=r<=limit: candidates.append((l,r))
    for x in (0.,limit):
        candidates.append((x,clip((total-x+weight*(x-d))/(1+weight))))
        candidates.append((clip((total-x+weight*(x+d))/(1+weight)),x))
    return min(candidates,key=lambda lr:(sum(lr)-total)**2+weight*(lr[0]-lr[1]-d)**2)


class ClosedLoopVesselController:
    def __init__(self, vessel, trim):
        if trim is None:
            raise ValueError('No feasible reference trim')
        self.vessel, self.trim = vessel, trim
        self.integral = 0.0  # integral contribution in newtons
        ref = trim['state']
        p = calculate_propeller(trim['port_rpm'], ref.u)
        q = calculate_propeller(trim['starboard_rpm'], ref.u)
        self.feedforward_thrust = p['thrust_n']+q['thrust_n']
        self.feedforward_moment = vessel.dynamics.thruster_offset*(p['thrust_n']-q['thrust_n'])

    def step(self, wind_speed, wind_direction, dt=0.1):
        if not math.isfinite(dt) or not 0 < dt <= .1:
            raise ValueError('Invalid dt')
        s, ref = self.vessel.state, self.trim['state']
        b = self.vessel.dynamics.thruster_offset
        eu = ref.u-s.u
        eh = heading_error(ref.heading,s.heading)
        trial = max(-300.,min(300.,self.integral+30*eu*dt))
        total = self.feedforward_thrust+150*eu+trial
        moment = self.feedforward_moment+200*eh-250*s.r
        limit=0. if s.u<0 else calculate_propeller(calculate_maximum_rpm(s.u),s.u)['thrust_n']
        left,right=allocate_thrust(total,moment,b,limit,weight=1.0)
        if s.u < 0:
            rpm1=rpm2=0.
        else:
            rpm1=solve_propeller_rpm(left,s.u)['rpm']
            rpm2=solve_propeller_rpm(right,s.u)['rpm']
        z=self.vessel.step(wind_speed,wind_direction,rpm1,rpm2,
                           self.trim['rotor_angle_1'],self.trim['rotor_angle_2'],dt)
        actual=z['port']['thrust_n']+z['starboard']['thrust_n']
        # Tracking anti-windup: account for allocation AND actual power limits.
        self.integral=max(-300.,min(300.,trial+2*dt*(actual-total)))
        return dict(z, surge_error_mps=eu, heading_error_rad=eh,
                    requested_thrust_n=total, actual_thrust_n=actual,
                    integral_thrust_n=self.integral)


def run_tests():
    assert abs(math.degrees(heading_error(1,359))-2)<1e-9
    print('Heading wrap: PASSED')
    for name,w,direction in [('Calm',0,0),('Headwind',8,0),('Crosswind',8,270)]:
        trim=optimize_trim(0,1,w,direction)
        assert trim is not None
        ref=trim['state']
        vessel=CoupledVessel(replace(ref,u=ref.u*.8,heading=(ref.heading+10)%360))
        controller=ClosedLoopVesselController(vessel,trim)
        for _ in range(1200):
            z=controller.step(w,direction)
            assert z['energy']['power_available']
        eu=abs(vessel.state.u-ref.u)
        eh=abs(math.degrees(heading_error(ref.heading,vessel.state.heading)))
        print(f'{name}: surge error {eu:.4f} m/s, heading error {eh:.3f} deg')
        assert eu<.08 and eh<8, name
        assert abs(vessel.battery.get_summary()['energy_balance_error_wh'])<1e-7
        print(name+' regulation: PASSED')
    trim=optimize_trim(0,1,0,0)
    vessel=CoupledVessel(initial_soc=0)
    controller=ClosedLoopVesselController(vessel,trim)
    for _ in range(100):
        z=controller.step(0,0)
        assert z['actual_thrust_n']==0 and abs(controller.integral)<=300
    assert not z['energy']['power_available']
    print('Empty battery and bounded anti-windup: PASSED')
    print('ALL CLOSED LOOP VESSEL CONTROLLER TESTS PASSED')

if __name__=='__main__':
    run_tests()
