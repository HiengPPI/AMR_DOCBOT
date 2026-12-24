"""Visual URDF in metres, built from the millimetre worksheet."""
from math import pi, radians
from xml.etree import ElementTree as ET

import yaml


def xyz(values):
    return ' '.join(f'{v / 1000:.6f}' for v in values)


def build_model(path, moving=False):
    with open(path) as stream:
        data = yaml.safe_load(stream)
    robot = ET.Element('robot', name='smart_agv')
    add = ET.SubElement
    colors = dict(navy='0.055 0.12 0.21', blue='0.05 0.43 0.76',
                  rubber='0.08 0.09 0.11', metal='0.58 0.68 0.76',
                  amber='1 0.55 0.04', mint='0.05 0.88 0.65', white='1 1 1')
    for name, rgb in colors.items():
        add(add(robot, 'material', name=name), 'color', rgba=rgb + ' 1')
    add(robot, 'link', name='base_link')

    def link(name, position, rotation='0 0 0', spin=False):
        joint = add(robot, 'joint', name=name + '_joint', type='continuous' if spin else 'fixed')
        if spin:
            add(joint, 'axis', xyz='0 1 0')
        add(joint, 'parent', link='base_link')
        add(joint, 'child', link=name)
        add(joint, 'origin', xyz=xyz(position), rpy=rotation)
        return add(robot, 'link', name=name)

    def shape(parent, color, size, offset=(0, 0, 0), axle=False):
        visual = add(parent, 'visual')
        add(visual, 'origin', xyz=xyz(offset), rpy=f'{pi/2} 0 0' if axle else '0 0 0')
        geom = add(visual, 'geometry')
        if len(size) == 3:
            add(geom, 'box', size=xyz(size))
        else:
            add(geom, 'cylinder', radius=str(size[0]/2000), length=str(size[1]/1000))
        add(visual, 'material', name=color)

    c = data['chassis']
    length, width, height = (c[k + '_mm'] for k in ('length', 'width', 'height'))
    floor = c['ground_clearance_mm']
    body = link('chassis_link', (c['front_overhang_mm']-length/2, 0, floor+height/2))
    shape(body, 'white', (length, width, height))
    shape(body, 'white', (length+1, width+1, height*.6), (0, 0, height*.08))
    shape(body, 'white', (length-12, width-12, 5), (0, 0, height/2-2))
    for side in (-1, 1):
        shape(body, 'amber', (3, 65, 18), (length/2, side*width*.32, 16))

    d = data['drive']
    for side, label in ((1, 'left'), (-1, 'right')):
        diameter, tire = d['wheel_diameter_mm'], d['wheel_width_mm']
        wheel = link(label+'_wheel_link', (0, side*d['wheel_separation_mm']/2, diameter/2), spin=moving)
        shape(wheel, 'rubber', (diameter, tire), axle=True)
        shape(wheel, 'metal', (diameter*.65, tire+3), axle=True)
        shape(wheel, 'blue', (diameter*.36, tire+6), axle=True)
        shape(wheel, 'amber', (diameter*.38, 3, 10),
              (diameter*.25, side*(tire/2+4), 0))
        rise = floor-diameter/2
        if rise > 0:
            shape(body, 'metal', (45, 15, rise),
                  (length/2-c['front_overhang_mm'], side*(d['wheel_separation_mm']/2-tire/2-10),
                   -(height+rise)/2))

    for caster in data['casters']:
        radius = caster['wheel_diameter_mm']/2
        tire = caster['wheel_width_mm']
        trail = caster['trail_mm'] or 0
        pivot = link(caster['name']+'_link', (caster['pivot_x_mm'], caster['pivot_y_mm'], radius))
        shape(pivot, 'rubber', (2*radius, tire), (-trail, 0, 0), True)
        shape(pivot, 'metal', (radius, tire+5), (-trail, 0, 0), True)
        if floor > 2*radius:
            shape(pivot, 'metal', (28, floor-2*radius), (0, 0, floor/2))
            for side in (-1, 1):
                shape(pivot, 'navy', (24+abs(trail), 6, radius+6),
                      (-trail/2, side*(tire/2+4), radius/2+3))

    def sensor(key, frame):
        s = data[key]
        angles = ' '.join(str(radians(s[k+'_deg'])) for k in ('roll', 'pitch', 'yaw'))
        return link(frame, [s[k+'_mm'] for k in 'xyz'], angles)

    laser = sensor('lidar', 'laser')
    lidar = data['lidar']
    dia, h = lidar['diameter_mm'] or 76, lidar['height_mm'] or 52
    plane = lidar['scan_plane_above_sensor_bottom_mm']
    shape(laser, 'rubber', (dia, h), (0, 0, 0 if plane is None else h/2-plane))
    shape(laser, 'amber', (dia+1, 6))
    shape(sensor('imu', 'imu_link'), 'mint',
          [data['imu'][k+'_mm'] or v for k, v in zip(('length', 'width', 'height'), (55, 38, 18))])
    ET.indent(robot)
    return ET.tostring(robot, encoding='unicode')
