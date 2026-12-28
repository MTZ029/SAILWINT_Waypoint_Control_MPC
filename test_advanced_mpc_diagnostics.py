import json,socket
from types import SimpleNamespace
from advanced_mpc_diagnostics import compact,DiagnosticPublisher

def check(ok,label):
    assert ok,label
    print('PASS | '+label)

def main():
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind(('127.0.0.1',0)); s.settimeout(2)
    t=[0.]; p=DiagnosticPublisher(s.getsockname()[1],lambda:t[0]); c=SimpleNamespace(generation=1,backend_generation=1,status='RUNNING',upload=True)
    d=compact({'events':[{'status':'ACCEPTED','reason':'x'*1000}],'latency_history':[{'measured_latency_s':float('nan')}],'energy_history':[{'candidate_final_energy_wh':801.}]})
    state=dict(status='RUNNING',simulation_only=True,mpc_diagnostics=d,navigation_metrics={'deadline_misses':1},prediction_horizon_s=25.)
    c.get_state=lambda:state
    def receive(): return json.loads(s.recv(8192))
    try:
        check(p.update(c),'UDP publication'); a=receive(); check(a['simulation_only'] and a['version']==1,'schema'); check(a['diagnostics']['state']['prediction_horizon_s']==25.,'horizon'); check(a['diagnostics']['navigation']['deadline_misses']==1,'timing'); check(a['diagnostics']['optimization']['latest_energy_history']['candidate_final_energy_wh']==801.,'energy'); check(d['latest_latency_history']['measured_latency_s'] is None,'nonfinite unavailable'); check(len(d['latest_events']['reason'])==256,'bounded text'); check(not p.update(c),'rate limit'); t[0]=1.; c.backend_generation=0; check(p.update(c),'replacement publication'); check(receive()['diagnostics'] is None,'no stale generation'); check(p.update(c,True),'shutdown publication'); check(receive()['status']=='CLOSING','shutdown status'); p.close(); check(not p.update(c),'closed'); print('CHECKS PASSED: 13 / 13')
    finally: p.close(); s.close()
if __name__=='__main__': main()
