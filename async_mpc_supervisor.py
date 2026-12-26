"""Simulation-only scheduler. Single owner calls tick; no rollout in tick."""
import math
from async_planning_pipeline import make_request
from safe_route_switching import activate, Policy

class AsyncMPCSupervisor:
    def __init__(self, worker, deadline, interval=30., latency=15., policy=Policy(), **settings):
        if not all(map(math.isfinite,(deadline,interval,latency))) or not 0 < latency < interval:
            raise ValueError('Invalid scheduling settings')
        self.worker, self.deadline, self.interval, self.latency = worker,deadline,interval,latency
        self.policy,self.settings=policy,dict(settings)
        self.state='IDLE'; self.next_plan=-math.inf; self.sequence=0
        self.pending=None; self.candidate=None; self.events=[]; self.version=None

    def record(self,t,status,reason=''):
        self.events.append(dict(time_s=t,status=status,reason=reason,request_id=self.sequence))

    def tick(self,active,wind,mission_version):
        t=active.vessel.time
        if self.version!=mission_version:
            self.version=mission_version; self.candidate=None; self.next_plan=t
        # Always drain outstanding work, even after mission completion/version change.
        if self.pending is not None:
            result=self.worker.poll()
            if result is not None:
                rid,version,activation=self.pending; self.pending=None
                if (version==mission_version and result.get('request_id')==rid and result.get('mission_version')==version and result.get('status')=='READY' and isinstance(result.get('activation_time'),(int,float)) and math.isclose(result['activation_time'],activation,rel_tol=0,abs_tol=1e-8)):
                    self.candidate=result; self.record(t,'READY')
                else:
                    self.record(t,'REJECTED',result.get('reason') or 'Invalid or unsuccessful result')
        if active.status!='RUNNING' or t>=self.deadline-1e-8:
            self.candidate=None; self.state='TERMINAL'; return self.state
        if self.candidate is not None:
            r=self.candidate; due=r['activation_time']
            if t<due-1e-8:
                self.state='WAIT_ACTIVATION'; return self.state
            self.candidate=None
            accepted=False
            if t-due<=self.policy.max_late_s:
                accepted=activate(active,r['decision'],mission_version,r['request_id'])
            self.record(t,'ACCEPTED' if accepted else 'REJECTED','' if accepted else 'Expired or state signature mismatch')
            self.state='IDLE'; return self.state
        if self.pending is not None:
            self.state='PLANNING'; return self.state
        self.state='IDLE'
        if t>=self.next_plan-1e-8 and t+self.latency<self.deadline:
            self.sequence+=1; self.next_plan=t+self.interval
            try:
                job=make_request(self.sequence,mission_version,active,wind,self.latency,self.deadline,self.policy,**self.settings)
                self.worker.submit(job)
            except Exception as exc:
                self.record(t,'ERROR',repr(exc)); return self.state
            self.pending=(self.sequence,mission_version,t+self.latency)
            self.state='PLANNING'; self.record(t,'SUBMITTED')
        return self.state
