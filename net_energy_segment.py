"""Simulation-only predictive segment evaluation; no navigation control."""
import math
from functools import lru_cache
from battery_management import BidirectionalBattery, PARAMETERS

class NetEnergySegmentEvaluator:
    def __init__(self, wind, battery_parameters=PARAMETERS, samples=20, trim=None):
        if not callable(wind) or not isinstance(samples,int) or not 1<=samples<=200:
            raise ValueError("Invalid wind provider or samples")
        if trim is None:
            from steady_state_optimizer import optimize_trim
            trim=optimize_trim
        self.wind=wind
        self.parameters=battery_parameters
        self.samples=samples
        # Exact keys: no rounding of weather, SOC or duration.
        self.trim=lru_cache(maxsize=4096)(trim)

    def evaluate_segment(self,start,end,speed,departure,deadline,remaining_energy):
        p=self.parameters
        if len(start)!=2 or len(end)!=2 or not all(math.isfinite(x) for x in (*start,*end,speed,departure,deadline,remaining_energy)):
            raise ValueError("Invalid segment inputs")
        if speed<=0 or departure<0 or not 0<=remaining_energy<=p.capacity_wh:
            raise ValueError("Invalid speed, time or battery")
        dx,dy=end[0]-start[0],end[1]-start[1]
        distance=math.hypot(dx,dy)
        duration=distance/speed
        if distance==0 or departure+duration>deadline:
            return None
        course=math.degrees(math.atan2(dx,dy))%360
        battery=BidirectionalBattery(p,100*remaining_energy/p.capacity_wh)
        dt=duration/self.samples
        history=[]
        for i in range(self.samples):
            f=(i+.5)/self.samples
            t=departure+f*duration
            w=self.wind(start[0]+f*dx,start[1]+f*dy,t)
            ws,wd=w["wind_speed_mps"],w["wind_direction_deg"]
            if not math.isfinite(ws) or ws<0 or not math.isfinite(wd):
                raise ValueError("Invalid forecast")
            trim=self.trim(course,speed,ws,wd%360,initial_soc=battery.soc,duration_s=dt)
            if trim is None:
                return None
            e=battery.update(trim["motor_w"],trim["wind_w"],dt)
            if not e["power_available"]:
                return None
            history.append(dict(time_s=t,wind_speed_mps=ws,wind_direction_deg=wd%360,
                                trim=trim,energy=e))
        summary=battery.get_summary()
        return dict(start=tuple(start),end=tuple(end),speed=speed,heading=course,
                    distance=distance,duration=duration,departure_time=departure,
                    arrival_time=departure+duration,energy_wh=remaining_energy-battery.energy_wh,
                    final_energy_wh=battery.energy_wh,final_soc=battery.soc,
                    samples=history,summary=summary)

def run_tests():
    def wind(x,y,t):
        return dict(wind_speed_mps=8,wind_direction_deg=270)
    def fixed_trim(course,speed,ws,wd,**kwargs):
        return dict(motor_w=100,wind_w=300 if ws else 0)
    e=NetEnergySegmentEvaluator(wind,samples=4,trim=fixed_trim)
    r=e.evaluate_segment((0,0),(3600,0),1,0,3600,800)
    assert math.isclose(r["final_energy_wh"],975.75)
    print("Charging propagation: PASSED")
    r=e.evaluate_segment((0,0),(3600,0),1,0,3600,990)
    assert math.isclose(r["final_energy_wh"],1000)
    assert r["summary"]["unused_generation_wh"]>0
    print("Full battery protection: PASSED")
    assert e.evaluate_segment((0,0),(100,0),1,0,99,800) is None
    print("Deadline rejection: PASSED")
    calm=lambda x,y,t:dict(wind_speed_mps=0,wind_direction_deg=0)
    e=NetEnergySegmentEvaluator(calm,samples=4,trim=fixed_trim)
    assert e.evaluate_segment((0,0),(3600,0),1,0,3600,1) is None
    print("Insufficient battery rejection: PASSED")
    r=e.evaluate_segment((0,0),(3600,0),1,0,3600,800)
    assert math.isclose(r["energy_wh"],115/.95)
    assert abs(r["summary"]["energy_balance_error_wh"])<1e-8
    print("Discharge and energy conservation: PASSED")
    e=NetEnergySegmentEvaluator(wind,samples=4)
    r=e.evaluate_segment((0,0),(0,60),1,0,60,800)
    assert r is not None and r["energy_wh"]<0
    print("Real trim integration: PASSED",r["energy_wh"],"Wh")
    print("ALL NET ENERGY SEGMENT TESTS PASSED")

if __name__=="__main__":
    run_tests()
