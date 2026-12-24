import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


def generate_simulation_urdf(
    source_urdf: Path,
    config_path: Path
) -> str:

    root = ET.parse(source_urdf).getroot()

    remove_invalid_geometry(root)
    configure_wheel_joints(root)

    configure_collisions(
        root,
        config_path / 'config' / 'collisions.yaml'
    )


    add_plugins(
        root,
        config_path / 'urdf' / 'plugins' / 'planar_drive.xml'
    )

    add_plugins(
        root,
        config_path / 'urdf' / 'plugins' / 'dual_lidar.xml'
    )

    add_plugins(
        root, 
        config_path / 'urdf' / 'plugins' / 'rgb_camera.xml'
    )

    ET.indent(root, space='  ')

    return ET.tostring(root, encoding='unicode')


def remove_invalid_geometry(root):

    for link in root.findall('link'):

        for tag in ('visual', 'collision'):

            for element in link.findall(tag):

                if element.find('geometry') is None:
                    link.remove(element)


def configure_wheel_joints(root):

    wheel_joints = [
        'lwheel1_Joint',
        'lwheel2_Joint',
        'rwheel1_Joint',
        'rwheel2_Joint'
    ]

    for name in wheel_joints:

        joint = root.find(f"joint[@name='{name}']")

        if joint is None:
            raise ValueError(f'Joint not found: {name}')

        joint.set('type', 'continuous')

        limit = joint.find('limit')

        if limit is None:
            limit = ET.SubElement(joint, 'limit')

        limit.attrib.pop('lower', None)
        limit.attrib.pop('upper', None)

        limit.set('effort', '10.0')
        limit.set('velocity', '20.0')


def configure_collisions(root, config_file):

    with open(config_file, 'r') as file:
        configurations = yaml.safe_load(file)

    for name, config in configurations.items():

        link = root.find(f"link[@name='{name}']")

        if link is None:
            raise ValueError(f'Link not found: {name}')

        # Remove the original collision geometry.
        for collision in link.findall('collision'):
            link.remove(collision)

        collision = ET.SubElement(link, 'collision')

        ET.SubElement(
            collision,
            'origin',
            {
                'xyz': config['xyz'],
                'rpy': '0 0 0'
            }
        )

        geometry = ET.SubElement(collision, 'geometry')

        if 'box' in config:

            ET.SubElement(
                geometry,
                'box',
                {'size': config['box']}
            )

        elif 'cylinder' in config:

            ET.SubElement(
                geometry,
                'cylinder',
                config['cylinder']
            )

        else:
            raise ValueError(
                f'Unsupported collision shape: {name}'
            )



def add_plugins(root, plugin_file):

    plugins = ET.parse(plugin_file).getroot()

    for gazebo in plugins.findall('gazebo'):
        root.append(gazebo)