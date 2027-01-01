"""Generate a private Compose override for exactly the selected USB boards."""

import json
from pathlib import Path
import re
import subprocess
import sys

from rover_supervisor.monitor import load_boards

REGISTRY = Path(__file__).with_name('boards.yaml')
STATE = Path.home() / '.shakhr'


def device_for(name, spec):
    override = STATE / f'{name}-device'
    path = override.read_text().strip() if override.exists() else spec['device']
    if not path:
        raise ValueError(f'{name}: set the verified USB by-id path in {override}')
    device = Path(path)
    if (device.parent != Path('/dev/serial/by-id') or not device.is_symlink()
            or not device.is_char_device()):
        raise ValueError(f'{name}: missing by-id device {path}. Check USB and {override}.')
    return device


def busy_ports():
    containers = subprocess.check_output(['docker', 'ps', '-q'], text=True).split()
    if not containers:
        return set()
    maps = subprocess.check_output(
        ['docker', 'inspect', '--format', '{{json .HostConfig.Devices}}', *containers], text=True)
    return {Path(entry['PathOnHost']).resolve() for row in maps.splitlines()
            for entry in (json.loads(row) or [])}


def compose(mode, selection):
    boards = load_boards(REGISTRY)
    if mode not in ('manual', 'telemetry') or (mode == 'manual' and selection not in ('drive', 'all')):
        raise ValueError('Manual operation requires drive feedback')
    names = [key for key, b in boards.items() if b['enabled']] if selection == 'all' else [selection]
    if mode == 'manual' and 'drive' not in names:
        raise ValueError('Manual operation requires the drive board to be enabled')
    occupied = busy_ports()
    services, identities = {}, {}
    for name in names:
        if not re.fullmatch('[a-z][a-z0-9_]*', name) or name not in boards:
            raise ValueError(f'Unknown board: {name}')
        spec = boards[name]
        if not spec['enabled']:
            raise ValueError(f'{name} disabled. Confirm device and feedback contract in {REGISTRY}.')
        device = device_for(name, spec)
        port = device.resolve()
        if port in occupied:
            raise ValueError(f'{name}: {port} is already assigned. Stop the other agent first.')
        occupied.add(port)
        if type(spec['baudrate']) is not int or spec['baudrate'] <= 0:
            raise ValueError(f'{name}: invalid baudrate')
        identities[name] = device.name
        services['agent_' + name] = {
            'image': 'microros/micro-ros-agent:jazzy',
            'container_name': spec['agent'],
            'devices': [f'{port}:/dev/rover_board'],
            'environment': {'ROS_DOMAIN_ID': '0', 'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'},
            'command': ['serial', '--dev', '/dev/rover_board', '-b', str(spec['baudrate']), '-v4'],
        }
        print(f'{name}: {device.name} -> {port}')
    services['drive'] = {
        'depends_on': list(services),
        'environment': {'DRIVE_MODE': mode, 'BOARD_DEVICES': json.dumps(identities)},
    }
    return {'services': services}


if __name__ == '__main__':
    try:
        config = compose(sys.argv[1], sys.argv[2])
        temp = STATE / 'agents.tmp'
        temp.write_text(json.dumps(config, indent=2))
        temp.replace(STATE / 'agents.json')
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        sys.exit(f'Cannot configure USB agents: {exc}')
