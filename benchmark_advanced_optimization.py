"""Isolated advanced optimization benchmark. Simulation only."""
import math
from contextlib import ExitStack
from statistics import median
from unittest.mock import patch
import profile_net_energy_optimized as baseline
import steady_state_optimizer_v4 as trim
import turbine_aerodynamics_v2 as shared
import turbine_aerodynamics as aero
import propeller_model_v4 as prop
import propeller_model_cached as cached_prop
from sailwint_parameters_v2 import PARAMETERS as turbine_parameters
from functools import partial


def advanced_run():
    # Explicit parameter forwarding avoids stale default arguments.
    rotor_options = partial(shared.calculate_shared_rotor_options,
                            parameters=turbine_parameters)
    turbine = partial(aero.calculate_turbine_aerodynamics,
                      parameters=turbine_parameters)
    solve = partial(prop.solve_propeller_rpm,
                    parameters=cached_prop.PARAMETERS)
    maximum = partial(prop.calculate_maximum_rpm,
                      parameters=cached_prop.PARAMETERS)
    forward = partial(cached_prop.calculate_propeller,
                      parameters=cached_prop.PARAMETERS)
    replacements = {
        'profile_net_energy_optimized.optimize_trim': trim.optimize_trim,
        'steady_state_optimizer_v4.calculate_shared_rotor_options': rotor_options,
        'steady_state_optimizer_v4.solve_propeller_rpm': solve,
        'propeller_model_v4.calculate_propeller': cached_prop.calculate_propeller,
        'propeller_model_v4.original_maximum': cached_prop.calculate_maximum_rpm,
        'propeller_model_v4.original_solve': cached_prop.solve_propeller_rpm,
        'closed_loop_vessel_controller_optimized.optimize_trim': trim.optimize_trim,
        'closed_loop_vessel_controller_optimized.solve_propeller_rpm': solve,
        'closed_loop_vessel_controller_optimized.calculate_maximum_rpm': maximum,
        'closed_loop_vessel_controller_optimized.calculate_propeller': forward,
        'waypoint_guidance_optimized.optimize_trim': trim.optimize_trim,
        'net_energy_segment_optimized.optimize_trim': trim.optimize_trim,
        'coupled_vessel_model_optimized.calculate_turbine_aerodynamics': turbine,
        'coupled_vessel_model_optimized.calculate_propeller': forward,
        'coupled_vessel_model_optimized.PROP': cached_prop.PARAMETERS,
        'limited_propeller_v2.calculate_propeller': forward,
        'limited_propeller_v2.PROP': cached_prop.PARAMETERS,
    }
    prop.calculate_maximum_rpm.cache_clear()
    try:
        with ExitStack() as stack:
            for name, value in replacements.items():
                stack.enter_context(patch(name, value))
            result, elapsed = baseline.run()
            info = prop.calculate_maximum_rpm.cache_info()
        print('RPM cache:', info)
        assert info.hits > 0 and info.misses > 0
        return result, elapsed
    finally:
        prop.calculate_maximum_rpm.cache_clear()


def compare(a, b):
    baseline.verify(a)
    baseline.verify(b)
    assert abs(a['energy_wh']-b['energy_wh']) < 1e-6
    assert abs(a['arrival_time']-b['arrival_time']) < 1e-5
    assert len(a['segments']) == len(b['segments'])
    for x,y in zip(a['segments'],b['segments']):
        assert x['speed'] == y['speed']
        assert math.dist(x['start'],y['start']) < 1e-5
        assert math.dist(x['end'],y['end']) < 1e-5
        assert abs(x['energy_wh']-y['energy_wh']) < 1e-6
    print('Route geometry, speed and segment energy regression PASSED')


def main():
    times = {'baseline': [], 'advanced': []}
    for i in range(3):
        results = {}
        order = ('baseline','advanced') if i%2==0 else ('advanced','baseline')
        for name in order:
            print(f'Run {i+1}/3: {name}', flush=True)
            result, elapsed = (baseline.run if name=='baseline' else advanced_run)()
            results[name] = result
            times[name].append(elapsed)
            print(f'Runtime: {elapsed:.6f} s', flush=True)
        compare(results['baseline'],results['advanced'])
    for name, values in times.items():
        print(f'{name}: min={min(values):.6f}, median={median(values):.6f}, max={max(values):.6f} s')
    a,b = median(times['baseline']),median(times['advanced'])
    print(f'Median speedup: {a/b:.3f}x')
    print(f'Median runtime reduction: {100*(1-b/a):.2f}%')
    print('ALL ADVANCED COMBINED BENCHMARK TESTS PASSED')

if __name__ == '__main__':
    main()
