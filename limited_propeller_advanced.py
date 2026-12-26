"""Simulation only. Fast path for power-feasible forward propulsion."""
import math
from propeller_model_cached import calculate_propeller, PARAMETERS as PROP


def reference(rpm, u, budget):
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


def limited_propeller(rpm, u, budget):
    if u < 0 or budget <= 0 or rpm == 0:
        return calculate_propeller(0, max(0,u))
    hi = min(rpm, PROP.max_rpm)
    p = calculate_propeller(hi,u)
    if p['feasible'] and p['electrical_power_w'] <= min(budget,PROP.rated_electrical_power_w):
        return p
    return reference(rpm,u,budget)


def run_tests():
    import random
    from time import perf_counter
    rng = random.Random(42)
    cases = [(r,u,b) for r in (0,100,500,1000,1500,2500,3000)
             for u in (-1,0,.5,1,2,3,6,10) for b in (0,1,50,250,1000,2000)]
    cases += [(rng.uniform(0,3000),rng.uniform(0,4),rng.uniform(0,2000)) for _ in range(5000)]
    t=perf_counter(); old=[reference(*c) for c in cases]; t1=perf_counter()-t
    t=perf_counter(); new=[limited_propeller(*c) for c in cases]; t2=perf_counter()-t
    errors={k:0. for k in ('rpm','thrust_n','electrical_power_w','torque_nm')}
    for c,a,b in zip(cases,old,new):
        assert a['feasible']==b['feasible'],c
        assert (a['rpm']==0)==(b['rpm']==0),c
        for k in errors:
            errors[k]=max(errors[k],abs(a[k]-b[k]))
            assert math.isclose(a[k],b[k],rel_tol=1e-10,abs_tol=1e-8),(c,k,a[k],b[k])
        assert b['electrical_power_w']<=max(0,min(c[2],PROP.rated_electrical_power_w))+1e-8,c
    print(f'Operating points: {len(cases)} PASSED')
    print('Maximum absolute errors:',errors)
    print(f'Original: {t1:.3f}s | Fast path: {t2:.3f}s | Speedup: {t1/t2:.2f}x')
    print('ALL BATTERY-LIMITED PROPELLER TESTS PASSED')

if __name__=='__main__':
    run_tests()
