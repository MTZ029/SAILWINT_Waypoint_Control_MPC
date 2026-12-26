"""Simulation-only independent planning process; Windows spawn compatible."""
from dataclasses import dataclass
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from time import perf_counter
import math

@dataclass(frozen=True)
class WindSnapshot:
    speed: float = 7.
    direction: float = 270.
    center: float | None = None
    def __call__(self,x,y,t):
        speed = self.speed if self.center is None else self.speed+3*math.exp(-((x-self.center)/35)**2)
        return dict(wind_speed_mps=speed,wind_direction_deg=self.direction)

@dataclass(frozen=True)
class Request:
    request_id: int
    state: object
    dynamics: object
    battery_parameters: object
    energy_wh: float
    time_s: float
    targets: tuple
    deadline: float
    wind: WindSnapshot
    reserve: float = 10.
    speeds: tuple = (.5,1.,2.)
    beam_width: int = 3
    detour_fraction: float = .25
    samples: int = 2
    horizon: float = 30.

def snapshot(request_id,vessel,targets,deadline,wind,**settings):
    return Request(request_id,vessel.state,vessel.dynamics,vessel.battery.parameters,vessel.battery.energy_wh,vessel.time,tuple(tuple(p) for p in targets),deadline,wind,**settings)

def solve_request(req):
    from coupled_vessel_model_advanced import CoupledVessel
    from net_energy_segment_advanced import HybridSegmentEvaluator
    from net_energy_route_planner_advanced import TransitionAwareRoutePlanner
    import os
    start=perf_counter()
    v=CoupledVessel(req.state,initial_soc=100*req.energy_wh/req.battery_parameters.capacity_wh,dynamics=req.dynamics,battery_parameters=req.battery_parameters)
    v.time=req.time_s
    p=TransitionAwareRoutePlanner(HybridSegmentEvaluator(req.wind,samples=req.samples,horizon=req.horizon),speeds=req.speeds,beam_width=req.beam_width,detour_fraction=req.detour_fraction)
    limit=req.deadline-req.reserve
    plan=p.solve(v,req.targets,limit) if limit>v.time else None
    if plan is None and limit<req.deadline and req.deadline>v.time:
        plan=p.solve(v,req.targets,req.deadline)
    return dict(request_id=req.request_id, snapshot_time=req.time_s,plan=plan,status='FEASIBLE' if plan and plan['segments'] else 'INFEASIBLE',solve_seconds=perf_counter()-start,pid=os.getpid())

class OptimizationWorker:
    def __init__(self):
        self._pool=ProcessPoolExecutor(max_workers=1,mp_context=get_context('spawn'))
        self._future=None
        self._request=None
        self._closed=False
    def submit(self,request):
        if self._closed: raise RuntimeError('Worker closed')
        if self._future is not None: raise RuntimeError('Previous request not collected')
        self._future=self._pool.submit(solve_request,request)
        self._request=request
        self._submitted=perf_counter()
    def poll(self):
        if self._future is None or not self._future.done(): return None
        try:
            result=self._future.result()
        except Exception as exc:
            result=dict(request_id=self._request.request_id,status='ERROR',plan=None,error=repr(exc))
        result['latency_seconds']=perf_counter()-self._submitted
        self._future=None
        self._request=None
        return result
    def close(self):
        self._closed=True
        self._pool.shutdown(wait=True,cancel_futures=True)
    def __enter__(self): return self
    def __exit__(self,*args): self.close()
