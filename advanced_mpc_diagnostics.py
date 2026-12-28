"""Bounded simulation-only MPC diagnostics, independent of control commands."""
import json, math, socket, time, uuid

def scalar(v):
    if v is None or type(v) in (bool,int): return v
    if type(v) is float: return v if math.isfinite(v) else None
    if isinstance(v,str): return v[:256]
    return None

def select(row, keys):
    return {k:scalar(row.get(k)) for k in keys.split()}

def compact(d):
    result={}
    for name,keys in [('events','time_s status reason request_id forecast_revision current_forecast_revision'),('energy_history','request_id mission_version forecast_revision time_s activation_time worker_status identity_valid revision_valid timing_valid incumbent_final_energy_wh candidate_final_energy_wh incumbent_evaluation_seconds candidate_evaluation_seconds accepted activated activation_status activation_reason decision_time_s reason'),('latency_history','time_s request_id worker_status used_horizon_s measured_latency_s previous_horizon_s next_horizon_s included reason upper_bound_limited')]:
        rows=d.get(name,[])
        result[name+'_count']=len(rows)
        result['latest_'+name]=select(rows[-1],keys) if rows else None
    return result

class DiagnosticPublisher:
    def __init__(self,port=14561,clock=time.monotonic):
        self.socket=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); self.socket.setblocking(False)
        self.address=('127.0.0.1',port); self.clock=clock; self.next_time=0.; self.sequence=0; self.session_id=uuid.uuid4().hex; self.failures=0; self.closed=False
    def update(self,coordinator,closing=False):
        if self.closed: return False
        now=self.clock()
        if now<self.next_time and not closing: return False
        self.next_time=now+.5
        try:
            generation=coordinator.generation; status=coordinator.status
            packet=dict(type='SAILWINT_MPC_DIAGNOSTICS',version=1,simulation_only=True,session_id=self.session_id,sequence=self.sequence,generation=generation,status='CLOSING' if closing else status,diagnostics=None)
            if not closing and status in ('RUNNING','PAUSED','SUCCESS','FAILED','ABORTED') and coordinator.upload is not None and coordinator.backend_generation==generation:
                state=coordinator.get_state()
                if state.get('simulation_only') is True and state.get('status')==status:
                    packet['diagnostics']=dict(state=select(state,'time_s mission_version forecast_revision supervisor_state optimization_pending candidate_pending route_activations energy_rejections prediction_horizon_s adaptive_latency'),navigation=select(state.get('navigation_metrics',{}),'ticks running_ticks overruns deadline_misses maximum_tick_seconds maximum_response_seconds maximum_lateness_seconds'),optimization=state.get('mpc_diagnostics'))
            raw=json.dumps(packet,allow_nan=False,separators=(',',':')).encode()
            if len(raw)>8192: raise ValueError('diagnostic packet too large')
            self.socket.sendto(raw,self.address); self.sequence+=1; return True
        except Exception:
            self.failures+=1; return False
    def close(self):
        if not self.closed: self.socket.close(); self.closed=True
