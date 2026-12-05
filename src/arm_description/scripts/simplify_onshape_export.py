# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "scipy", "trimesh", "networkx", "fast-simplification", "mujoco"]
# ///
"""Turn the raw Onshape URDF export of the arm into a small, sim-ready model.

    uv run src/arm_description/scripts/simplify_onshape_export.py ~/Documents/main_arm_assembly

What it does:
  * Keeps only the joints listed in onshape_export.KEEP; every other joint (bearings,
    gears, clevis pins, bolts) is frozen at its assembled position.
  * Fuses every link that no longer moves relative to its neighbours into one link,
    combining mass and inertia exactly.
  * Drops fasteners and tiny parts from the visuals (their mass is kept), decimates
    the rest and merges them into one binary STL per link and colour.
  * Gives every remaining part a convex-hull collision mesh.
  * Writes urdf/main_arm.generated.xacro, then runs compute_joint_limits.py.

The robot is urdf/main_arm.urdf.xacro: hand-edited, created by this script only if it
does not exist. It sets each joint's effort and velocity and includes the generated
file and one limits file: main_arm_limits.computed.xacro or main_arm_limits.manual.xacro
(hand-edited, also created only if missing). Re-run this after every Onshape re-export.
"""

import argparse
import collections
import re
import shutil
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

import compute_joint_limits
from onshape_export import (
    GENERATED_XACRO, KEEP, LIMITS_XACRO, MESH_DIR, MIMIC, MISPLACED, PACKAGE_MESH_URI,
    MANUAL_LIMITS_XACRO, MIMIC_LIMIT_MARGIN, ROBOT_XACRO, Export, actuator_fit_xml,
    onshape_limit, origin_matrix)

FASTENER = re.compile(r'screw|bolt|nut|washer|bhs|bhcs|shcs|rivet|m\d+x\d', re.I)
MIN_VISUAL_SIZE = 0.005    # m, bounding-box diagonal; smaller parts are dropped from visuals
MIN_COLLISION_SIZE = 0.025  # m, smaller parts get no collision hull
MAX_HULL_FACES = 150


def triangle_budget(diagonal):
    """Visual triangle budget for a part, by size (m)."""
    return int(np.clip(600 * diagonal / 0.1, 80, 2500))


def combined_inertial(export, body):
    total, moment, parts = 0.0, np.zeros(3), []
    for name in export.bodies[body]:
        if name in MISPLACED:
            continue
        inertial = export.links[name].find('inertial')
        if inertial is None or float(inertial.find('mass').get('value')) <= 0:
            continue
        mass = float(inertial.find('mass').get('value'))
        pose = export.in_body(name) @ origin_matrix(inertial.find('origin'))
        i = inertial.find('inertia').attrib
        tensor = np.array([
            [float(i['ixx']), float(i['ixy']), float(i['ixz'])],
            [float(i['ixy']), float(i['iyy']), float(i['iyz'])],
            [float(i['ixz']), float(i['iyz']), float(i['izz'])],
        ])
        parts.append((mass, pose[:3, 3], pose[:3, :3] @ tensor @ pose[:3, :3].T))
        total += mass
        moment += mass * pose[:3, 3]
    com = moment / total
    inertia = np.zeros((3, 3))
    for mass, center, tensor in parts:
        d = center - com
        inertia += tensor + mass * (d @ d * np.eye(3) - np.outer(d, d))
    return total, com, inertia


class MeshCache:
    def __init__(self, mesh_dir):
        self.dir = mesh_dir
        self.cache = {}

    def get(self, filename, scale):
        key = (filename, scale)
        if key not in self.cache:
            mesh = trimesh.load(self.dir / filename, force='mesh')
            mesh.apply_scale([float(v) for v in scale.split()])
            mesh.merge_vertices()
            self.cache[key] = decimate(mesh, triangle_budget(np.linalg.norm(mesh.extents)))
        return self.cache[key]


def decimate(mesh, target):
    if len(mesh.faces) <= target:
        return mesh
    points, faces = fast_simplification.simplify(
        mesh.vertices, mesh.faces, target_reduction=1 - target / len(mesh.faces))
    if len(faces) <= 2 * target:
        return trimesh.Trimesh(points, faces)
    # Quadric decimation stalls on meshes made of many open shells (gears, belts):
    # fall back to snapping vertices to a grid, coarser until under budget.
    cell = np.linalg.norm(mesh.extents) / 400
    while True:
        clustered = cluster_vertices(mesh, cell)
        if len(clustered.faces) <= 2 * target:
            return clustered
        cell *= 1.3


def cluster_vertices(mesh, cell):
    """Merge all vertices within each grid cell into one; drop collapsed faces."""
    _, inverse = np.unique(np.floor(mesh.vertices / cell).astype(np.int64),
                           axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    count = inverse.max() + 1
    centers = np.zeros((count, 3))
    np.add.at(centers, inverse, mesh.vertices)
    centers /= np.bincount(inverse, minlength=count)[:, None]
    faces = inverse[mesh.faces]
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2])
                  & (faces[:, 0] != faces[:, 2])]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    return trimesh.Trimesh(centers, faces[np.sort(first)])


def convex_hull(mesh):
    hull = mesh.convex_hull
    if len(hull.faces) > MAX_HULL_FACES:
        points, faces = fast_simplification.simplify(
            hull.vertices, hull.faces, target_reduction=1 - MAX_HULL_FACES / len(hull.faces))
        hull = trimesh.Trimesh(points, faces).convex_hull
    return hull


def build(export, out_dir):
    """Write merged meshes; return per-body data for the URDF."""
    visual_dir, collision_dir = out_dir / 'visual', out_dir / 'collision'
    for d in (visual_dir, collision_dir):
        shutil.rmtree(d, ignore_errors=True)
        d.mkdir(parents=True)
    meshes = MeshCache(export.dir / 'meshes')
    stats = collections.Counter()
    bodies = {}
    for body, members in export.bodies.items():
        name = export.link_name[body]
        by_color = collections.defaultdict(list)
        hulls = []
        for link in members:
            if link in MISPLACED:
                stats['misplaced_dropped'] += len(export.links[link].findall('visual'))
                continue
            for visual in export.links[link].findall('visual'):
                geometry = visual.find('geometry/mesh')
                filename = Path(geometry.get('filename')).name
                mesh = meshes.get(filename, geometry.get('scale', '1 1 1'))
                stats['source_parts'] += 1
                if FASTENER.search(filename) or FASTENER.search(link):
                    stats['fasteners_dropped'] += 1
                    continue
                size = np.linalg.norm(mesh.extents)
                if size < MIN_VISUAL_SIZE:
                    stats['tiny_dropped'] += 1
                    continue
                placed = mesh.copy()
                placed.apply_transform(export.in_body(link) @ origin_matrix(visual.find('origin')))
                color = visual.find('material/color')
                rgba = color.get('rgba') if color is not None else '0.7 0.7 0.7 1'
                by_color[tuple(round(float(v), 2) for v in rgba.split())].append(placed)
                if size >= MIN_COLLISION_SIZE:
                    hulls.append(convex_hull(placed))
        visuals = []
        for i, (rgba, parts) in enumerate(sorted(by_color.items())):
            path = visual_dir / f'{name}_{i}.stl'
            trimesh.util.concatenate(parts).export(path)
            visuals.append((path.name, rgba))
        collisions = []
        for i, hull in enumerate(hulls):
            path = collision_dir / f'{name}_hull_{i}.stl'
            hull.export(path)
            collisions.append(path.name)
        bodies[body] = {
            'name': name, 'visuals': visuals, 'collisions': collisions,
            'inertial': combined_inertial(export, body),
        }
    return bodies, stats


def joint_axis(joint):
    return [float(v) for v in joint.find('axis').get('xyz').split()]


def origin_tag(t):
    xyz = ' '.join(f'{v:.6g}' for v in t[:3, 3])
    rpy = ' '.join(f'{v:.6g}' for v in Rotation.from_matrix(t[:3, :3]).as_euler('xyz'))
    return f'<origin xyz="{xyz}" rpy="{rpy}"/>'


def joint_limit_xml(name, kind):
    """The <limit> of a joint, from its <name>_min / _max (the limits file
    main_arm.urdf.xacro includes) and its effort and velocity. A mimic joint follows
    its leader by the actuator fit (actuator_fit_xml), over the leader's limits."""
    if name in MIMIC:
        leader, multiplier, offset = MIMIC[name], f'{name}_multiplier', f'{name}_offset'
        ends = f'{multiplier} * {leader}_min, {multiplier} * {leader}_max'
        return [
            f'    <mimic joint="{leader}" multiplier="${{{multiplier}}}"'
            f' offset="${{radians({offset})}}"/>',
            f'    <limit lower="${{radians(min({ends}) + {offset}) - {MIMIC_LIMIT_MARGIN}}}"'
            f' upper="${{radians(max({ends}) + {offset}) + {MIMIC_LIMIT_MARGIN}}}"'
            ' effort="100" velocity="10"/>',
        ]
    effort_velocity = f'effort="${{{name}_effort}}" velocity="${{{name}_velocity}}"'
    if kind == 'prismatic':  # mm -> m
        return [f'    <limit lower="${{{name}_min / 1000.0}}" upper="${{{name}_max / 1000.0}}"'
                f' {effort_velocity}/>']
    return [  # degrees -> rad; no limits -> continuous
        f'    <xacro:if value="${{{name}_min is None}}">',
        f'      <limit {effort_velocity}/>',
        '    </xacro:if>',
        f'    <xacro:unless value="${{{name}_min is None}}">',
        f'      <limit lower="${{radians({name}_min)}}" upper="${{radians({name}_max)}}"'
        f' {effort_velocity}/>',
        '    </xacro:unless>',
    ]


def write_generated(export, bodies, path):
    colors = sorted({rgba for b in bodies.values() for _, rgba in b['visuals']})
    color_name = {rgba: f'color_{i}' for i, rgba in enumerate(colors)}
    out = [
        '<?xml version="1.0"?>',
        '<!-- Generated by scripts/simplify_onshape_export.py from the Onshape export. Do not',
        '     edit: included by main_arm.urdf.xacro, after the file that sets the joint',
        '     limits. -->',
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="main_arm">',
        *actuator_fit_xml(),
    ]
    for rgba, name in color_name.items():
        out.append(f'  <material name="{name}"><color rgba="{" ".join(map(str, rgba))}"/>'
                   '</material>')
    for body, data in bodies.items():
        mass, com, inertia = data['inertial']
        out += [
            f'  <link name="{data["name"]}">',
            '    <inertial>',
            f'      <origin xyz="{" ".join(f"{v:.6g}" for v in com)}" rpy="0 0 0"/>',
            f'      <mass value="{mass:.6g}"/>',
            '      <inertia ' + ' '.join(
                f'{k}="{inertia[a, b]:.6g}"' for k, (a, b) in
                zip(['ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'],
                    [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)])) + '/>',
            '    </inertial>',
        ]
        for filename, rgba in data['visuals']:
            out += [
                '    <visual>',
                f'      <geometry><mesh filename="{PACKAGE_MESH_URI}/visual/{filename}"/>'
                '</geometry>',
                f'      <material name="{color_name[rgba]}"/>',
                '    </visual>',
            ]
        for filename in data['collisions']:
            out.append(
                '    <collision><geometry>'
                f'<mesh filename="{PACKAGE_MESH_URI}/collision/{filename}"/>'
                '</geometry></collision>')
        out.append('  </link>')
    for export_name, (name, kind, child) in KEEP.items():
        _, parent_body, child_body, world_axis = export.generated_joint(export_name)
        if name in MIMIC:
            joint_type = kind
        elif kind == 'revolute':
            joint_type = f"${{'continuous' if {name}_min is None else 'revolute'}}"
        else:
            joint_type = 'prismatic'
        axis = np.linalg.inv(export.frame[child_body])[:3, :3] @ world_axis
        out += [
            f'  <joint name="{name}" type="{joint_type}">'
            + (f'  <!-- follows {MIMIC[name]} -->' if name in MIMIC else ''),
            f'    <parent link="{export.link_name[parent_body]}"/>',
            f'    <child link="{child}"/>',
            '    ' + origin_tag(np.linalg.inv(export.frame[parent_body])
                                @ export.frame[child_body]),
            f'    <axis xyz="{" ".join(f"{v:.6g}" for v in axis)}"/>',
            *joint_limit_xml(name, kind),
            '  </joint>',
        ]
    out.append('</robot>')
    path.write_text('\n'.join(out) + '\n')


ROBOT_XACRO_HEAD = """<?xml version="1.0"?>
<!-- The main arm. Hand-edited: the scripts never overwrite this file.

  effort (N m or N) and velocity (rad/s or m/s) are placeholders until the motor and
  gearing numbers are known.
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="main_arm">
  <!-- Joint limits: keep exactly one of these two lines uncommented. -->
  <xacro:include filename="main_arm_limits.computed.xacro"/>
  <!-- <xacro:include filename="main_arm_limits.manual.xacro"/> -->
"""

MANUAL_LIMITS_HEAD = """<?xml version="1.0"?>
<!-- Manual joint limits. Hand-edited: the scripts never overwrite this file.

  Used when main_arm.urdf.xacro includes this file instead of
  main_arm_limits.computed.xacro, so it sets every joint. It started as a copy of the
  computed limits and is never updated.

  Degrees for rotating joints, mm for sliding ones. For no limit on a rotating joint
  (continuous), set both its min and max to ${None}.
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
"""


def manual_limits(name):
    """A joint's lines for the manual file, starting from its computed limits."""
    text = LIMITS_XACRO.read_text() if LIMITS_XACRO.exists() else ''
    lines = [f'  <!-- {name} -->']
    for end in ('min', 'max'):
        match = re.search(rf'name="{name}_{end}" value="([^"]*)"', text)
        lines.append(f'  <xacro:property name="{name}_{end}"'
                     f' value="{match.group(1) if match else 0}"/>')
    return lines


def effort_velocity(name):
    return [
        f'  <!-- {name} -->',
        f'  <xacro:property name="{name}_effort" value="100"/>',
        f'  <xacro:property name="{name}_velocity" value="3"/>',
    ]


def ensure_robot_xacro(path, manual_path):
    """Create the hand-edited robot and manual limits files if missing; report what they
    lack."""
    names = [name for name, _, _ in KEEP.values() if name not in MIMIC]
    if not manual_path.exists():
        lines = [MANUAL_LIMITS_HEAD.rstrip('\n')]
        for name in names:
            lines += manual_limits(name)
        manual_path.write_text('\n'.join(lines + ['</robot>']) + '\n')
        print(f'created {manual_path}')
    if not path.exists():
        lines = [ROBOT_XACRO_HEAD]
        for name in names:
            lines += effort_velocity(name) + ['']
        lines += ['  <xacro:include filename="main_arm.generated.xacro"/>', '</robot>']
        path.write_text('\n'.join(lines) + '\n')
        print(f'created {path}')
    text, manual = path.read_text(), manual_path.read_text()
    for name in names:
        missing = [p for p in ('effort', 'velocity') if f'name="{name}_{p}"' not in text]
        if missing:
            print(f'WARNING: {path.name} has no {", ".join(name + "_" + p for p in missing)}.'
                  ' Add:\n' + '\n'.join(effort_velocity(name)))
        if any(f'name="{name}_{end}"' not in manual for end in ('min', 'max')):
            print(f'WARNING: {manual_path.name} has no limits for {name}. Add:\n'
                  + '\n'.join(manual_limits(name)))
    active = re.sub(r'<!--.*?-->', '', text, flags=re.DOTALL)
    included = [f.name for f in (LIMITS_XACRO, manual_path) if f'filename="{f.name}"' in active]
    if len(included) != 1:
        print(f'WARNING: {path.name} includes {" and ".join(included) or "neither"} of'
              f' {LIMITS_XACRO.name} and {manual_path.name}: keep exactly one.')
    for checked, checked_text in ((path, text), (manual_path, manual)):
        old = sorted(set(re.findall(r'name="(\w+_(?:lower|upper))"', checked_text)))
        if old:
            print(f'WARNING: {checked.name} sets {", ".join(old)}, which nothing reads any'
                  ' more: limits are <joint>_min and <joint>_max.')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('export_dir', help='unzipped Onshape export (has urdf/ and meshes/)')
    parser.add_argument('--no-limits', action='store_true',
                        help='skip computing joint limits (compute_joint_limits.py)')
    args = parser.parse_args()

    export = Export(args.export_dir)
    bodies, stats = build(export, MESH_DIR)
    print(f'{len(export.links)} links -> {len(bodies)}; {dict(stats)}')
    write_generated(export, bodies, GENERATED_XACRO)
    size = sum(p.stat().st_size for p in MESH_DIR.rglob('*.stl'))
    print(f'wrote {GENERATED_XACRO} and {len(list(MESH_DIR.rglob("*.stl")))} meshes'
          f' ({size / 1e6:.1f} MB)')
    if not args.no_limits:
        compute_joint_limits.run(export)
    else:
        print('--no-limits: the shoulder actuator fit is zero (its pivots stay put) until'
              ' compute_joint_limits.py runs')
        if not LIMITS_XACRO.exists():  # placeholders so the robot still builds
            limits = {name: (onshape_limit(export.joints[k]) or (-0.05, 0.05))
                      if kind == 'prismatic' else None for k, (name, kind, _) in KEEP.items()}
            limits.update({leader: (0.0, 0.0) for leader in MIMIC.values()})  # not continuous
            compute_joint_limits.write_limits(limits, {},
                                              note=' Placeholders: not computed yet.')
    # After the limits: a new manual limits file starts from them.
    ensure_robot_xacro(ROBOT_XACRO, MANUAL_LIMITS_XACRO)


if __name__ == '__main__':
    main()
