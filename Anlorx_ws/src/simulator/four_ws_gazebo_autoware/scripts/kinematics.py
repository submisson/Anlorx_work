"""Read the simulated wheel centres for the common Anlorx four-wheel adapter."""
from xml.etree import ElementTree as ET


def geometry(urdf, config):
    root = ET.parse(urdf)
    xy = []
    for label in ('FL', 'FR', 'RL', 'RR'):
        def origin(joint):
            return tuple(map(float, root.find(f"joint[@name='{joint}_{label}_joint']/origin").get('xyz').split()))
        mount, hub = origin('susp'), origin('wheel')
        xy.append((mount[0]+hub[0], mount[1]+hub[1]))
    return xy, float(config['wheel_base']), float(config['wheel_radius']), float(config['max_steer_angle'])
