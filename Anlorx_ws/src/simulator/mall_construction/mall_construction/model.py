"""Configure the CAD-derived simulation URDF and both Gazebo sensor extrinsics."""
import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml


# Materials for meshes whose COLLADA files do not contain a material definition.
# URDF colors are used by RViz; Gazebo material scripts make the same colors
# explicit in Gazebo Classic.
VISUAL_MATERIALS = {
    "base_link": ("body_blue", "0.10 0.28 0.55 1.0", "Gazebo/Blue"),
    "susp_FL": ("suspension_grey_susp_FL", "0.48 0.53 0.58 1.0", "Gazebo/Grey"),
    "susp_FR": ("suspension_grey_susp_FR", "0.48 0.53 0.58 1.0", "Gazebo/Grey"),
    "susp_RL": ("suspension_grey_susp_RL", "0.48 0.53 0.58 1.0", "Gazebo/Grey"),
    "susp_RR": ("suspension_grey_susp_RR", "0.48 0.53 0.58 1.0", "Gazebo/Grey"),
    "steer_FL": ("steering_red_steer_FL", "0.78 0.10 0.06 1.0", "Gazebo/Red"),
    "steer_FR": ("steering_red_steer_FR", "0.78 0.10 0.06 1.0", "Gazebo/Red"),
    "steer_RL": ("steering_red_steer_RL", "0.78 0.10 0.06 1.0", "Gazebo/Red"),
    "steer_RR": ("steering_red_steer_RR", "0.78 0.10 0.06 1.0", "Gazebo/Red"),
    "wheel_FL": ("tire_black_wheel_FL", "0.035 0.035 0.035 1.0", "Gazebo/Black"),
    "wheel_FR": ("tire_black_wheel_FR", "0.035 0.035 0.035 1.0", "Gazebo/Black"),
    "wheel_RL": ("tire_black_wheel_RL", "0.035 0.035 0.035 1.0", "Gazebo/Black"),
    "wheel_RR": ("tire_black_wheel_RR", "0.035 0.035 0.035 1.0", "Gazebo/Black"),
}


def apply_visual_materials(model):
    """Add matching URDF/RViz and Gazebo Classic materials to unpainted meshes."""
    for link_name, (material_name, rgba, gazebo_material) in VISUAL_MATERIALS.items():
        link = model.find(f"./link[@name='{link_name}']")
        if link is None:
            continue
        visual = link.find("visual")
        if visual is None:
            continue
        material = visual.find("material")
        if material is None:
            material = ET.SubElement(visual, "material", {"name": material_name})
        else:
            material.set("name", material_name)
        color = material.find("color")
        if color is None:
            color = ET.SubElement(material, "color")
        color.set("rgba", rgba)

        gazebo = next((item for item in model.findall("gazebo")
                       if item.get("reference") == link_name), None)
        if gazebo is None:
            gazebo = ET.SubElement(model, "gazebo", {"reference": link_name})
        gz_material = gazebo.find("material")
        if gz_material is None:
            gz_material = ET.SubElement(gazebo, "material")
        gz_material.text = gazebo_material


def parameters(path):
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def matrix(pose):
    x, y, z, r, p, a = pose
    sr, sp, sa = map(math.sin, (r, p, a))
    cr, cp, ca = map(math.cos, (r, p, a))
    return np.array([[ca*cp, ca*sp*sr-sa*cr, ca*sp*cr+sa*sr, x],
                     [sa*cp, sa*sp*sr+ca*cr, sa*sp*cr-ca*sr, y],
                     [-sp, cp*sr, cp*cr, z], [0, 0, 0, 1]])


def xyzrpy(t):
    c = math.hypot(t[0, 0], t[1, 0])
    pitch = math.atan2(-t[2, 0], c)
    if c < 1e-9:
        roll, yaw = math.atan2(-t[1, 2], t[1, 1]), 0.0
    else:
        roll, yaw = math.atan2(t[2, 1], t[2, 2]), math.atan2(t[1, 0], t[0, 0])
    return [*t[:3, 3], roll, pitch, yaw]


def numbers(values):
    return ' '.join(format(float(v), '.15g') for v in values)


def configure(template, kit_config, vehicle_share, crop_config, samples, pattern='', sync_initialpose_to_gazebo=False):
    if not 1 <= samples <= 20000:
        raise ValueError('points_per_frame must be in [1, 20000] per sensor')
    model = ET.parse(template).getroot()
    kit = parameters(kit_config / 'sensors_calibration.yaml')['base_link']
    mounts = parameters(kit_config / 'sensor_kit_calibration.yaml')['sensor_kit_base_link']
    poses = {}
    for joint in model.findall('joint'):
        frame = joint.find('child').get('link')
        parent = joint.find('parent').get('link')
        if frame == 'sensor_kit_base_link' or parent == 'sensor_kit_base_link':
            data = (kit if frame == 'sensor_kit_base_link' else mounts)[frame]
            pose = [float(data[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
            if not all(map(math.isfinite, pose)):
                raise ValueError(f'Nonfinite calibration for {frame}')
            joint.find('origin').attrib.update(xyz=numbers(pose[:3]), rpy=numbers(pose[3:]))
            poses[frame] = matrix(pose)
    for mesh in model.findall('.//mesh'):
        rel = mesh.attrib['filename'].split('package://four_ws_vehicle_description/', 1)[1]
        mesh.set('filename', (vehicle_share / rel).resolve(strict=True).as_uri())
    base_kit = poses['sensor_kit_base_link']
    # Add explicit materials before Gazebo converts the URDF to SDF.
    apply_visual_materials(model)

    drive = model.find(".//plugin[@name='four_ws_drive']")
    if drive is not None:
        sync = drive.find("sync_initialpose_to_gazebo")
        if sync is None:
            sync = ET.SubElement(drive, "sync_initialpose_to_gazebo")
        sync.text = "true" if sync_initialpose_to_gazebo else "false"

    lidar = model.find(".//plugin[@name='four_ws_mid360']")
    lidar.find('points_per_frame').text = str(samples)
    if pattern:
        ET.SubElement(lidar, 'pattern_csv').text = str(pattern)
    for filename in ('crop_box_filter_self.param.yaml', 'crop_box_filter_mirror.param.yaml'):
        bounds = parameters(crop_config / filename)['/**']['ros__parameters']
        crop = ET.SubElement(lidar, 'crop')
        for tag, key in [('lower', 'min_'), ('upper', 'max_')]:
            ET.SubElement(crop, tag).text = numbers(bounds[key+axis] for axis in 'xyz')
    for i in range(1, 6):
        name = f'mid360_l{i}'
        head = ET.SubElement(lidar, 'head')
        ET.SubElement(head, 'frame').text = name
        ET.SubElement(head, 'topic').text = f'/sensing/lidar/l{i}/pointcloud_before_sync'
        ET.SubElement(head, 'pose').text = numbers(xyzrpy(base_kit @ poses[name+'_base_link']))
    imu = model.find(".//sensor[@name='four_ws_imu']")
    imu.find('pose').text = numbers(xyzrpy(base_kit @ poses['tamagawa/imu_link']))
    return ET.tostring(model, encoding='unicode')
