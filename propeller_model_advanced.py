"""Simulation only: analytical inverse thrust, original limits retained."""
import math
from functools import lru_cache
from propeller_model_cached import (PARAMETERS, PropellerParameters, calculate_propeller,
                             calculate_maximum_rpm as original_maximum, solve_propeller_rpm as original_solve)


@lru_cache(maxsize=16384)
def calculate_maximum_rpm(boat_speed, parameters=PARAMETERS):
    """Bracketed Newton solve; original map verifies the power boundary."""
    u = float(boat_speed)
    if not math.isfinite(u) or u < 0:
        raise ValueError('Invalid vessel speed')
    p = parameters
    if min(p.water_density,p.diameter_m,p.kq_zero,p.total_efficiency,p.max_rpm,p.rated_electrical_power_w)<=0 or p.kq_slope<0:
        return original_maximum(u,p)
    cap=p.rated_electrical_power_w
    if calculate_propeller(p.max_rpm,u,p)['electrical_power_w']<=cap:
        return p.max_rpm
    a=2*math.pi*p.water_density*p.diameter_m**5*p.kq_zero/p.total_efficiency
    b=2*math.pi*p.water_density*p.diameter_m**4*p.kq_slope*u/p.total_efficiency
    lo,hi=0.,p.max_rpm/60
    n=hi
    for _ in range(60):
        f=n*n*(a*n-b)-cap
        if abs(f)<=1e-10: break
        if f>0: hi=n
        else: lo=n
        derivative=n*(3*a*n-2*b)
        candidate=n-f/derivative if derivative>0 else (lo+hi)/2
        n=candidate if lo<candidate<hi else (lo+hi)/2
    rpm=min(p.max_rpm,60*n)
    # Resolve floating-point boundary using the original forward map.
    for _ in range(32):
        if calculate_propeller(rpm,u,p)['electrical_power_w']<=cap:
            nxt=math.nextafter(rpm,math.inf)
            if nxt>p.max_rpm or calculate_propeller(nxt,u,p)['electrical_power_w']>cap:
                return rpm
            rpm=nxt
        else:
            rpm=math.nextafter(rpm,0.)
    return original_maximum(u,p)


def solve_propeller_rpm(required_thrust, boat_speed, parameters=PARAMETERS):
    t, u = float(required_thrust), float(boat_speed)
    if not math.isfinite(t) or t < 0 or not math.isfinite(u) or u < 0:
        raise ValueError('Invalid thrust or speed')
    p = parameters
    if t == 0:
        return original_solve(t, u, p)
    maximum_rpm = calculate_maximum_rpm(u, p)
    maximum = calculate_propeller(maximum_rpm, u, p)
    if not maximum['feasible']:
        return dict(calculate_propeller(0, u, p), requested_thrust_n=t,
                    thrust_shortfall_n=t, saturated=True)
    if t > maximum['thrust_n']:
        return dict(maximum, requested_thrust_n=t,
                    thrust_shortfall_n=t-maximum['thrust_n'], saturated=True)
    a = p.water_density*p.diameter_m**4*p.kt_zero
    b = p.water_density*p.diameter_m**3*p.kt_slope*u
    if a <= 0 or b < 0:
        return original_solve(t, u, p)
    rpm = min(maximum_rpm, 60*(b+math.sqrt(b*b+4*a*t))/(2*a))
    result = calculate_propeller(rpm, u, p)
    if not result['feasible'] or not math.isclose(result['thrust_n'], t, rel_tol=1e-10, abs_tol=1e-10):
        return original_solve(t, u, p)
    return dict(result, requested_thrust_n=t,
                thrust_shortfall_n=max(0., t-result['thrust_n']), saturated=False)


def run_tests():
    from time import perf_counter
    from random import Random
    rng = Random(42)
    cases = [(u,t) for u in (0,.1,.5,1,2,3,5,10,20) for t in (0,1e-6,1,25,50,100,200,10000)]
    cases += [(rng.uniform(0,5),rng.uniform(0,300)) for _ in range(5000)]
    def run(fn):
        start=perf_counter(); results=[]
        for u,t in cases:
            try: results.append(fn(t,u))
            except RuntimeError: results.append(None)
        return results,perf_counter()-start
    from propeller_model_v2 import solve_propeller_rpm as v2
    for u in [i/100 for i in range(1001)]:
        a,b=original_maximum(u),calculate_maximum_rpm(u)
        assert math.isclose(a,b,abs_tol=1e-8,rel_tol=1e-10),(u,a,b)
        assert calculate_propeller(b,u)['electrical_power_w']<=PARAMETERS.rated_electrical_power_w
    print('Maximum RPM boundary: 1001 cases PASSED')
    old,ta=run(original_solve); _,tv=run(v2); new,tb=run(solve_propeller_rpm)
    print(f'V2: {tv:.3f}s | V3: {tb:.3f}s | Incremental speedup: {tv/tb:.2f}x')
    errors={k:0. for k in ('rpm','thrust_n','electrical_power_w','torque_nm')}
    for a,b in zip(old,new):
        if a is None or b is None:
            assert a is b
            continue
        for k in ('feasible','saturated'): assert a[k]==b[k], (k,a,b)
        for k in errors:
            errors[k]=max(errors[k],abs(a[k]-b[k]))
            assert math.isclose(a[k],b[k],rel_tol=1e-9,abs_tol=1e-8),(k,a,b)
    for t,u in [(-1,1),(1,-1),(float('nan'),1),(1,float('inf'))]:
        try: solve_propeller_rpm(t,u)
        except ValueError: pass
        else: raise AssertionError('Invalid input accepted')
    print('Operating points:',len(cases))
    print('Matching RuntimeError cases:',sum(a is None for a in old))
    print('Maximum absolute errors:',errors)
    print(f'Original: {ta:.3f}s | Analytical: {tb:.3f}s | Speedup: {ta/tb:.2f}x')
    print('ALL MAXIMUM RPM OPTIMIZATION TESTS PASSED')

if __name__=='__main__': run_tests()
