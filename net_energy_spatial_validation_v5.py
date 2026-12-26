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


import argparse
import inspect
import net_energy_spatial_validation_v4 as validation


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', choices=['stationary_field','shifting_field','both'], default='both')
    args = parser.parse_args()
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
    replacements['net_energy_spatial_validation_v4.optimize_trim'] = trim.optimize_trim
    # Clone only the runner to isolate its output directory; keep its globals
    # shared so the dependency substitutions apply to the actual mission.
    source = inspect.getsource(validation.run)
    old = "data/net_energy_spatial_validation_v4"
    assert source.count(old) == 1
    namespace = {}
    exec(compile(source.replace(old, 'data/net_energy_spatial_validation_v5'), __file__, 'exec'), validation.__dict__, namespace)
    scenarios = ('stationary_field','shifting_field') if args.scenario == 'both' else (args.scenario,)
    prop.calculate_maximum_rpm.cache_clear()
    try:
        with ExitStack() as stack:
            for name, value in replacements.items():
                stack.enter_context(patch(name, value))
            rows = namespace['run'](scenarios, ('A','B','C'))
            print('RPM cache:', prop.calculate_maximum_rpm.cache_info())
        validation.validate(rows)
        mpc = [r for r in rows if r['method'] == 'C']
        print('Total MPC solve time:', sum(r['total_solve_s'] for r in mpc))
        print('Worst MPC solve:', max(r['max_solve_s'] for r in mpc))
        print('Timing target:', 'PASSED' if all(r['solves_over_30s']==0 for r in mpc) else 'REVIEW')
    finally:
        prop.calculate_maximum_rpm.cache_clear()


if __name__ == '__main__':
    main()
