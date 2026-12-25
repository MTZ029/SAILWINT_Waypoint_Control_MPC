"""Preliminary 3-DOF wind-powered vessel simulation. Not for navigation."""
import math
from dataclasses import dataclass
from sailwint_parameters import PARAMETERS
from turbine_aerodynamics import (calculate_turbine_aerodynamics,
    TURBINE_1_POSITION, TURBINE_2_POSITION)
from propeller_model import calculate_propeller, PARAMETERS as PROP
from battery_management import BidirectionalBattery, PARAMETERS as BAT

@dataclass(frozen=True)
class VesselState:
    x: float = 0.0  # east [m]
    y: float = 0.0  # north [m]
    heading: float = 0.0  # clockwise from north [deg]
    u: float = 0.0
    v: float = 0.0
    r: float = 0.0  # rad/s

@dataclass(frozen=True)
class DynamicsParameters:
    mass: float = PARAMETERS.vessel_mass_kg
    yaw_inertia: float = 800.0
    surge_drag: float = 25.0
    sway_drag: float = 150.0
    yaw_drag: float = 300.0  # linear Nm/(rad/s)
    thruster_offset: float = 0.75


def apparent_wind(state, speed, direction):
    beta = math.radians(direction-state.heading)
    ax = -speed*math.cos(beta)-state.u
    ay = -speed*math.sin(beta)-state.v
    return math.hypot(ax,ay), math.degrees(math.atan2(-ay,-ax)) if math.hypot(ax,ay)>1e-9 else 0.0


def limited_propeller(rpm, u, budget):
    # Existing propeller map supports forward inflow only. No reverse model.
    if u < 0 or budget <= 0 or rpm == 0:
        return calculate_propeller(0, max(0,u))
    hi = min(rpm, PROP.max_rpm)
    lo = 0.0
    for _ in range(45):
        mid = (lo+hi)/2
        p = calculate_propeller(mid,u)
        if p['electrical_power_w'] <= min(budget,PROP.rated_electrical_power_w):
            lo = mid
        else:
            hi = mid
    p = calculate_propeller(lo,u)
    return p if p['feasible'] else calculate_propeller(0,u)


class CoupledVessel:
    def __init__(self, state=VesselState(), initial_soc=80.0,
                 dynamics=DynamicsParameters(), battery_parameters=BAT):
        self.state = state
        self.dynamics = dynamics
        if not all(math.isfinite(z) and z>0 for z in vars(dynamics).values()):
            raise ValueError('Invalid dynamics parameters')
        if not all(math.isfinite(z) for z in vars(state).values()):
            raise ValueError('Invalid state')
        self.battery = BidirectionalBattery(battery_parameters,initial_soc)
        self.time = 0.0

    def step(self, wind_speed, wind_direction, port_rpm=0.0,
             starboard_rpm=0.0, rotor_angle_1=None, rotor_angle_2=None, dt=0.1):
        vals = (wind_speed,wind_direction,port_rpm,starboard_rpm,dt)
        if not all(math.isfinite(z) for z in vals) or min(wind_speed,port_rpm,starboard_rpm)<0 or not 0<dt<=0.1:
            raise ValueError('Invalid inputs; use 0 < dt <= 0.1 s')
        s,d,b = self.state,self.dynamics,self.battery
        aw,beta = apparent_wind(s,wind_speed,wind_direction)
        t1 = calculate_turbine_aerodynamics(aw,beta,beta if rotor_angle_1 is None else rotor_angle_1,TURBINE_1_POSITION)
        t2 = calculate_turbine_aerodynamics(aw,beta,beta if rotor_angle_2 is None else rotor_angle_2,TURBINE_2_POSITION)
        generation = t1['electrical_power_w']+t2['electrical_power_w']
        available = generation+min(b.parameters.max_discharging_power_w,b.energy_wh*b.parameters.discharging_efficiency*3600/dt)
        budget = max(0,available-b.parameters.auxiliary_power_w)
        p = limited_propeller(port_rpm,s.u,PROP.rated_electrical_power_w)
        q = limited_propeller(starboard_rpm,s.u,PROP.rated_electrical_power_w)
        requested = p['electrical_power_w']+q['electrical_power_w']
        if requested > budget:
            p = limited_propeller(port_rpm,s.u,budget*p['electrical_power_w']/requested)
            q = limited_propeller(starboard_rpm,s.u,budget*q['electrical_power_w']/requested)
        motor = p['electrical_power_w']+q['electrical_power_w']
        fx = t1['surge_force_n']+t2['surge_force_n']
        fy = t1['sway_force_n']+t2['sway_force_n']
        mz = t1['yaw_moment_nm']+t2['yaw_moment_nm']
        du = (p['thrust_n']+q['thrust_n']+fx-d.surge_drag*s.u*abs(s.u))/d.mass+s.v*s.r
        dv = (fy-d.sway_drag*s.v*abs(s.v))/d.mass-s.u*s.r
        dr = (mz+d.thruster_offset*(p['thrust_n']-q['thrust_n'])-d.yaw_drag*s.r)/d.yaw_inertia
        u,v,r = s.u+dt*du,s.v+dt*dv,s.r+dt*dr
        h = math.radians(s.heading)+dt*(s.r+r)/4
        um,vm = (s.u+u)/2,(s.v+v)/2
        new = VesselState(s.x+dt*(um*math.sin(h)+vm*math.cos(h)),s.y+dt*(um*math.cos(h)-vm*math.sin(h)),(s.heading+math.degrees(dt*(s.r+r)/2))%360,u,v,r)
        if not all(math.isfinite(z) for z in vars(new).values()):
            raise RuntimeError('Nonfinite dynamics')
        energy = b.update(motor,generation,dt)
        self.state = new
        self.time += dt
        return dict(state=new, apparent_wind_mps=aw, relative_wind_deg=beta,
                    port=p,starboard=q,turbine_1=t1,turbine_2=t2,
                    wind_force_x_n=fx,wind_force_y_n=fy,wind_moment_nm=mz,
                    reverse_inflow_unsupported=s.u<0, motor_power_limited=requested>budget,
                    energy=energy)


def run_tests():
    def check(name, condition):
        assert condition,name
        print(name+': PASSED')
    a=CoupledVessel(); a.step(0,0)
    check('Calm stationary',a.state==VesselState())
    a=CoupledVessel(); a.step(0,0,1000,1000)
    check('Propulsion acceleration',a.state.u>0 and abs(a.state.r)<1e-12)
    a=CoupledVessel(); h=a.step(8,0)
    check('Headwind force and generation',h['wind_force_x_n']<0 and h['energy']['wind_power_w']>0)
    a=CoupledVessel(); t=a.step(8,180)
    check('Tailwind propulsion',a.state.u>0 and t['wind_force_x_n']>0)
    a=CoupledVessel(); a.step(8,90)
    check('Crosswind drift',a.state.v<0)
    a=CoupledVessel(); a.step(0,0,1000,0)
    check('Differential steering',a.state.r>0)
    a=CoupledVessel(VesselState(u=1)); old=a.battery.energy_wh; a.step(8,180,300,300)
    check('Charging while moving',a.battery.energy_wh>old)
    a=CoupledVessel(initial_soc=0); z=a.step(0,0,1000,1000)
    check('Empty battery prevents thrust',z['port']['thrust_n']==0 and z['energy']['unmet_demand_w']>0)
    a=CoupledVessel();
    for _ in range(100): a.step(8,180,1000,800)
    check('Electrical conservation',abs(a.battery.get_summary()['energy_balance_error_wh'])<1e-8)
    def simulate(dt):
        a=CoupledVessel()
        for _ in range(round(20/dt)): a.step(5,180,800,800,dt=dt)
        return a.state
    a,c=simulate(.1),simulate(.05)
    check('Time-step sensitivity',abs(a.u-c.u)<.02 and math.hypot(a.x-c.x,a.y-c.y)<.2)
    check('Lateral apparent wind',abs(apparent_wind(VesselState(v=2),0,0)[0]-2)<1e-9)
    print('ALL COUPLED VESSEL MODEL TESTS PASSED')

if __name__=='__main__': run_tests()
