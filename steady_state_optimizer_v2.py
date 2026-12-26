"""Simulation-only steady course/speed trim search, not a navigation controller."""
import math
from coupled_vessel_model import VesselState, DynamicsParameters, apparent_wind, CoupledVessel
from turbine_aerodynamics import calculate_turbine_aerodynamics, TURBINE_1_POSITION, TURBINE_2_POSITION
from propeller_model import solve_propeller_rpm
from battery_management import BidirectionalBattery


def optimize_trim(course, speed, wind_speed, wind_direction, initial_soc=80, duration_s=60, yaw_offsets=(-60,-30,0,30,60)):
    """Grid search crab heading and rotor yaw; exact surge/yaw trim, approximate sway trim."""
    if not all(math.isfinite(x) for x in (course,speed,wind_speed,wind_direction,duration_s)) or speed<=0 or wind_speed<0 or duration_s<=0:
        raise ValueError('Invalid operating point')
    yaw_offsets = tuple(yaw_offsets)
    d= DynamicsParameters(); best=None
    for crab in range(-60,61,2):
        h=(course+crab)%360; a=math.radians(-crab)
        u,v=speed*math.cos(a),speed*math.sin(a)
        s=VesselState(heading=h,u=u,v=v)
        aw,beta=apparent_wind(s,wind_speed,wind_direction)
        left_rotors = [calculate_turbine_aerodynamics(aw,beta,beta+o,TURBINE_1_POSITION) for o in yaw_offsets]
        right_rotors = [calculate_turbine_aerodynamics(aw,beta,beta+o,TURBINE_2_POSITION) for o in yaw_offsets]
        for o1,t1 in zip(yaw_offsets,left_rotors):
            for o2,t2 in zip(yaw_offsets,right_rotors):
                fx=t1['surge_force_n']+t2['surge_force_n']; fy=t1['sway_force_n']+t2['sway_force_n']; mz=t1['yaw_moment_nm']+t2['yaw_moment_nm']
                sway=fy-d.sway_drag*v*abs(v)
                if abs(sway)>5: continue
                total=d.surge_drag*u*abs(u)-fx; diff=-mz/d.thruster_offset
                left,right=(total+diff)/2,(total-diff)/2
                if min(left,right)<-1e-8: continue
                p=solve_propeller_rpm(max(0,left),u); q=solve_propeller_rpm(max(0,right),u)
                if p['saturated'] or q['saturated']: continue
                motor=p['electrical_power_w']+q['electrical_power_w']; wind=t1['electrical_power_w']+t2['electrical_power_w']
                b=BidirectionalBattery(initial_soc=initial_soc); e=b.update(motor,wind,duration_s)
                if not e['power_available']: continue
                cost=b.net_energy_consumed_wh
                result=dict(state=s,course_deg=course,speed_mps=speed,crab_deg=crab,rotor_angle_1=beta+o1,rotor_angle_2=beta+o2,port_rpm=p['rpm'],starboard_rpm=q['rpm'],motor_w=motor,wind_w=wind,net_bus_w=e['net_bus_demand_w'],battery_change_wh=-cost,final_soc=b.soc,sway_residual_n=sway,energy_wh_per_km=cost/(speed*duration_s/1000))
                if best is None or (cost,abs(sway),motor)<(-best['battery_change_wh'],abs(best['sway_residual_n']),best['motor_w']): best=result
    return best


def run_tests():
    a=optimize_trim(0,1,0,0); assert a and a['motor_w']>0 and a['battery_change_wh']<0
    print('Calm propulsion: PASSED')
    b=optimize_trim(0,1,8,0); assert b and b['wind_w']>0
    print('Headwind generation: PASSED')
    c=optimize_trim(0,1,0,0,initial_soc=0); assert c is None
    print('Empty battery feasibility: PASSED')
    for r,w,di in [(a,0,0),(b,8,0)]:
        vessel=CoupledVessel(r['state']); z=vessel.step(w,di,r['port_rpm'],r['starboard_rpm'],r['rotor_angle_1'],r['rotor_angle_2']); s=z['state']; assert abs(s.u-r['state'].u)<1e-7 and abs(s.r)<1e-7 and abs(s.v-r['state'].v)<=.1*5/300+1e-8
    print('Coupled plant trim consistency: PASSED')
    print('Course | Speed | Motor W | Wind W | Battery Wh/km')
    for course in range(0,360,45):
        for speed in (0.5,1,2):
            r=optimize_trim(course,speed,8,270)
            print(f'{course:3} | {speed:4.1f} | '+(f"{r['motor_w']:8.2f} | {r['wind_w']:8.2f} | {r['energy_wh_per_km']:9.2f}" if r else 'NO FEASIBLE GRID TRIM'))
    print('ALL STEADY STATE OPTIMIZER TESTS PASSED')

def benchmark():
    from steady_state_optimizer import optimize_trim as original
    from time import perf_counter
    cases = [(c,s,w,d,soc,30) for c in (0,90,180,270)
             for s in (.5,1,2) for w in (0,5,8,14,25)
             for d in (0,270) for soc in (0,80,100)]
    t=perf_counter(); expected=[original(*x) for x in cases]; old=perf_counter()-t
    t=perf_counter(); actual=[optimize_trim(*x) for x in cases]; new=perf_counter()-t
    for x,a,b in zip(cases,expected,actual):
        assert a==b, (x,a,b)
    print(f'Exact trim regression: {len(cases)} cases PASSED')
    print(f'Original: {old:.3f}s | Optimized: {new:.3f}s | Speedup: {old/new:.2f}x')
    print('ALL TURBINE REUSE TESTS PASSED')

if __name__=='__main__':
    benchmark()
