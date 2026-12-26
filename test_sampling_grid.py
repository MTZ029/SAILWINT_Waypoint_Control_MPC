from sampling_grid import align_horizon
import math

for raw, expected in [(15.,15.),(16.3001905,16.4),(13.749821,13.8),(5.443004,5.5),(25.,25.),(3.,3.)]:
    assert align_horizon(raw)==expected, (raw,expected)
for i in range(3000,25001):
    raw=i/1000
    aligned=align_horizon(raw)
    assert raw <= aligned <= 25
    assert aligned-raw < .1+1e-12
    assert math.isclose(aligned*10,round(aligned*10),abs_tol=1e-10)
for raw in [0,-1,float('nan'),float('inf')]:
    try: align_horizon(raw)
    except ValueError: pass
    else: raise AssertionError(raw)
print('ALL SAMPLING GRID UNIT CHECKS PASSED')
