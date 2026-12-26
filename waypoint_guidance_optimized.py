"""Simulation-only experimental LOS guidance with filtered slip and heading slew."""
import math
from dataclasses import replace
from coupled_vessel_model_optimized import CoupledVessel
from closed_loop_vessel_controller_optimized import ClosedLoopVesselController
from steady_state_optimizer_optimized import optimize_trim


def los_course(start, end, position, lookahead=25.):
    dx,dy=end[0]-start[0],end[1]-start[1]
    length=math.hypot(dx,dy)
    if length<=0 or lookahead<=0 or not all(math.isfinite(x) for x in (*start,*end,*position,lookahead)):
        raise ValueError('Invalid LOS geometry')
    x,y=position[0]-start[0],position[1]-start[1]
    along=(x*dx+y*dy)/length
    cross=(x*dy-y*dx)/length  # positive to starboard
    target=min(length,max(0.,along+lookahead))
    tx,ty=start[0]+target*dx/length,start[1]+target*dy/length
    return math.degrees(math.atan2(tx-position[0],ty-position[1]))%360,cross


class WaypointGuidance:
    def __init__(self,vessel,start,end,speed,lookahead=25.,radius=2.,refresh=2.):
        if not all(math.isfinite(x) and x>0 for x in (speed,lookahead,radius,refresh)):
            raise ValueError('Invalid guidance settings')
        self.vessel,self.start,self.end=vessel,start,end
        self.speed,self.lookahead,self.radius,self.refresh=speed,lookahead,radius,refresh
        self.filtered_slip=math.degrees(math.atan2(vessel.state.v,max(.2,vessel.state.u)))
        self.heading_reference=vessel.state.heading
        self.controller=None; self.next_update=0.; self.status='RUNNING'; self.reason=''

    def step(self,wind_speed,wind_direction,dt=.1):
        if self.status!='RUNNING': return self.status
        s=self.vessel.state
        if math.dist((s.x,s.y),self.end)<=self.radius:
            self.status='SUCCESS'; return self.status
        if self.vessel.time>=self.next_update-1e-8:
            course,_=los_course(self.start,self.end,(s.x,s.y),self.lookahead)
            reference_speed=min(self.speed,max(.3,math.dist((s.x,s.y),self.end)*.05)) if wind_speed<1 else self.speed
            trim=optimize_trim(course,reference_speed,wind_speed,wind_direction,initial_soc=self.vessel.battery.soc,duration_s=self.refresh)
            if trim is None:
                self.status='FAILED'; self.reason='No feasible guidance trim'; return self.status
            old=self.controller
            self.controller=ClosedLoopVesselController(self.vessel,trim)
            if old is not None: self.controller.integral=old.integral
            self.next_update=self.vessel.time+self.refresh
        # Correct predicted crab angle using measured sideslip.
        course,_=los_course(self.start,self.end,(s.x,s.y),self.lookahead)
        slip=math.degrees(math.atan2(s.v,max(.2,s.u)))
        self.filtered_slip += (1-math.exp(-dt/2.0))*(slip-self.filtered_slip)
        target=(course-self.filtered_slip)%360
        error=(target-self.heading_reference+180)%360-180
        self.heading_reference=(self.heading_reference+max(-5*dt,min(5*dt,error)))%360
        ref=self.controller.trim['state']
        self.controller.trim=dict(self.controller.trim,state=replace(ref,heading=self.heading_reference))
        z=self.controller.step(wind_speed,wind_direction,dt)
        if not z['energy']['power_available'] or z['reverse_inflow_unsupported']:
            self.status='FAILED'; self.reason='Power or reverse inflow limitation'
        elif math.dist((self.vessel.state.x,self.vessel.state.y),self.end)<=self.radius:
            self.status='SUCCESS'
        return self.status


def run_tests():
    c,e=los_course((0,0),(0,100),(10,0)); assert e==10 and 270<c<360
    c,e=los_course((0,0),(0,100),(-10,0)); assert e==-10 and 0<c<90
    print('LOS correction signs: PASSED')
    for name,w,d in [('Calm',0,0),('Crosswind',8,270)]:
        trim=optimize_trim(0,1,w,d); assert trim
        vessel=CoupledVessel(replace(trim['state'],x=5,y=0))
        g=WaypointGuidance(vessel,(0,0),(0,100),1.)
        for _ in range(2500):
            if g.step(w,d)!='RUNNING': break
        err=math.dist((vessel.state.x,vessel.state.y),g.end)
        print(name,g.status,g.reason,'error',round(err,3),'time',round(vessel.time,1))
        assert g.status=='SUCCESS',name
        assert abs(vessel.battery.get_summary()['energy_balance_error_wh'])<1e-7
    print('ALL WAYPOINT GUIDANCE TESTS PASSED')

if __name__=='__main__': run_tests()
