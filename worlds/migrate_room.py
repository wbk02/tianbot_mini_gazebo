"""将 GPLv3 Classic room_mini.world 转换为 Harmonic SDF。"""

from copy import deepcopy
import hashlib
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

SOURCE_BLOB = 'a9401ee244014999fe72ba97b9ca23af87ca8623'

# 对原网格同时用作 collision 的道具，采用同类几何的近似尺寸，单位 m。
MESH_PROXIES = {
    'cube_20k': ('box', {'size': '0.4 0.4 0.4'}, 0.2),
    'construction_barrel': ('cylinder', {'radius': '0.27', 'length': '0.78'}, 0.39),
    'first_2015_trash_can': ('cylinder', {'radius': '0.30', 'length': '0.82'}, 0.41),
    'drc_practice_blue_cylinder': ('cylinder', {'radius': '0.29', 'length': '0.88'}, 0.44),
}


def convert(source, destination):
    content = source.read_bytes()
    git_blob = hashlib.sha1(f'blob {len(content)}\0'.encode() + content).hexdigest()
    if git_blob != SOURCE_BLOB:
        raise ValueError(f'Unexpected room source: {git_blob}')
    root = ET.fromstring(content)
    root.set('version', '1.9')
    for pose in root.iter('pose'):
        frame = pose.attrib.pop('frame', None)
        if frame:
            pose.set('relative_to', frame)
    world = root.find('world')
    world.set('name', 'room_mini')
    for tag in ('state', 'gui', 'physics'):
        world.remove(world.find(tag))
    physics = ET.SubElement(world, 'physics', {'name': 'mini', 'type': 'ignored'})
    ET.SubElement(physics, 'max_step_size').text = '0.004'
    ET.SubElement(physics, 'real_time_factor').text = '1'

    for model in world.findall('model'):
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                geometry = collision.find('geometry')
                mesh = geometry.find('mesh')
                if mesh is None:
                    continue
                asset = mesh.findtext('uri').split('/')[2]
                shape, dimensions, height = MESH_PROXIES[asset]
                geometry.remove(mesh)
                primitive = ET.SubElement(geometry, shape)
                for key, value in dimensions.items():
                    ET.SubElement(primitive, key).text = value
                pose = collision.find('pose')
                if pose is None:
                    pose = ET.SubElement(collision, 'pose')
                pose.text = f'0 0 {height} 0 0 0'
            for visual in tuple(link.findall('visual')):
                if visual.find('geometry/mesh') is not None:
                    link.remove(visual)
                    for collision in link.findall('collision'):
                        primitive = ET.SubElement(link, 'visual', {
                            'name': f"{visual.get('name')}_{collision.get('name')}"})
                        primitive.append(deepcopy(collision.find('geometry')))
                        if collision.find('pose') is not None:
                            primitive.append(deepcopy(collision.find('pose')))
                        ET.SubElement(ET.SubElement(primitive, 'material'), 'diffuse').text = '0.35 0.48 0.58 1'
                else:
                    material = visual.find('material')
                    if material is not None and material.find('script') is not None:
                        material.remove(material.find('script'))
                        if material.find('diffuse') is None:
                            ET.SubElement(material, 'diffuse').text = '0.65 0.65 0.65 1'

    root.insert(0, ET.Comment(' Derived from tianbot/tianbot_mini_gazebo 37fe8b27, GPLv3. See README.md. '))
    ET.indent(root)
    ET.ElementTree(root).write(destination, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    convert(Path(sys.argv[1]), Path(sys.argv[2]))
