"""Numerical relative-phase demonstration (not physical drone simulation).

Run: python -m examples.phase_recovery_demo
"""
import math
from swarm_planner.phase_sync import LocalPhaseCoordinator


def example(name,lag_pattern,n=4,duration=1.0):
    ids=[f'D{i+1}' for i in range(n)]
    sync=LocalPhaseCoordinator(ids)
    radius=.56/(2*math.sin(math.pi/n))+.10
    output=None
    for _ in range(round(duration/.02)):
        output=sync.update(dict(zip(ids,lag_pattern)),.02,
                circle_radius=radius,rotation_omega=2*math.pi/18,
                horizontal_clearance=.50)
    print(f'\n{name} ({n} drones, after {duration:.1f} s):')
    for d in ids:
        print(f' {d}: lag={output.relative_lag_seconds[d]:+.3f}s, '
              f'local reference rate={output.rates[d]:.3f}x, '
              f'phase-time offset={output.offset_seconds[d]:+.3f}s')
    print(f' Average reference rate={sum(output.rates.values())/n:.5f}x, '
          f'coordination saturation={output.saturated}')


if __name__=='__main__':
    example('One drone lagging',[.18,0.,0.,0.])
    example('Simultaneous lag and lead',[.19,-.12,.12,-.08])
    example('All drones lag equally',[.17,.17,.17,.17])
    example('Conflicting ten-drone lag patterns',
            [.17,-.11,.10,0.,.15,-.12,.08,0.,.16,-.09],n=10)
