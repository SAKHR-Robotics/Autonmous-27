"""Read-only decoding of steering_node's 21-field state. No steering publishers."""

import math


def describe(msg):
    values = msg.data
    if len(values) != 21 or not all(map(math.isfinite, values)) or values[8] not in (0, 1):
        return {'status': 'invalid'}
    angles = ' / '.join(f'{angle:.1f}°' for angle in values[:4])
    faults = [f'{wheel}={code:g}' for wheel, code in zip(('FL', 'FR', 'RL', 'RR'), values[9:13]) if code]
    detail = 'Fault ' + ', '.join(faults) if faults else ('Enabled' if values[8] else 'Motors off')
    return {'status': 'fault' if faults else 'fresh', 'detail': f'{detail} · {angles}',
            'angles_deg': list(values[:4])}
