"""Shared by simplify_onshape_export.py and compute_joint_limits.py: which joints the
arm keeps, and the raw Onshape export as a tree of rigid bodies."""

import collections
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

# Export joint -> (new name, type, name of the link it moves). Everything else is frozen.
KEEP = {
    'revolute_2': ('shoulder_pitch', 'revolute', 'upper_arm_link'),
    'revolute_1': ('elbow_pitch', 'revolute', 'elbow_link'),
    'revolute_2_2': ('forearm_roll', 'revolute', 'forearm_link'),
    'revolute_1_6': ('wrist_pitch', 'revolute', 'wrist_link'),
    'revolute_3': ('wrist_roll', 'revolute', 'claw_link'),
    'slider_2': ('gripper', 'prismatic', 'jaw_link'),
    # The linear actuator that drives the shoulder (see ROD_ON_ARM).
    'revolute_1_1': ('shoulder_actuator_pivot', 'revolute', 'actuator_cylinder_link'),
    'slider_1': ('shoulder_actuator_rod_pivot', 'revolute', 'actuator_rod_link'),
}
ROOT_NAME = 'base_link'

# The shoulder actuator closes a loop (base -> cylinder -> rod -> upper arm), which a
# URDF tree cannot express. The loop is cut at the slide instead of at the pin: the
# rod hangs off the upper arm at its rod-end pin, the cylinder off the base at its
# pivot, and both pivots follow the shoulder through <mimic>. Those two angles are
# almost linear in the shoulder angle, so the fit keeps rod and cylinder aligned to a
# fraction of a degree, while each stays exactly on its own pin.
ROD_ON_ARM = {
    'joint': 'shoulder_actuator_rod_pivot',
    'parent': 'upper_arm_link',
    'pin_link': 'cut_extrude14_1',  # export link whose origin is the rod-end pin
    'pin_joint': 'cylindrical_1',  # export joint whose axis is the pin's
    'stroke_joint': 'slider_1',  # export joint with the actuator's stroke
}
# Joints that follow another joint instead of being degrees of freedom.
MIMIC = {'shoulder_actuator_pivot': 'shoulder_pitch',
         'shoulder_actuator_rod_pivot': 'shoulder_pitch'}
PASSIVE = set(MIMIC)
# A mimic joint's limits are its fitted line over its leader's range, widened by this
# (rad) so the leader can reach its own limits.
MIMIC_LIMIT_MARGIN = 0.02

# The block of main_arm.generated.xacro holding the shoulder actuator's fit:
# simplify_onshape_export.py writes it with zeros, compute_joint_limits.py fills it in.
FIT_BEGIN = '  <!-- Shoulder actuator fit, from scripts/compute_joint_limits.py.'
FIT_END = '  <!-- End of shoulder actuator fit. -->'


def actuator_fit_xml(mimic=None, report=None):
    """The fit as xacro properties: each actuator pivot follows its leader with a
    multiplier and an offset (degrees). Zeros (pivots fixed) until computed."""
    lines = [FIT_BEGIN, '       Each pivot = multiplier * its leader + offset (degrees). -->']
    for name in MIMIC:
        multiplier, offset = mimic[name] if mimic else (0.0, 0.0)
        comment = (report or {}).get(name, 'not computed yet')
        comment = comment.replace('--', '-').replace('\n', '\n       ')
        lines += [
            f'  <!-- {name}: {comment} -->',
            f'  <xacro:property name="{name}_multiplier" value="{multiplier:.6f}"/>',
            f'  <xacro:property name="{name}_offset" value="{np.degrees(offset):.4f}"/>',
        ]
    return lines + [FIT_END]

# Export links (with their frozen subtrees) that the exporter hung off the wrong
# parent: link -> link whose body they really move with.
REATTACH = {
    'cut_extrude1': 'cut_extrude1_1',  # other side of the shoulder pivot (was a mimic joint)
    'prt1005_wt_01__fillet4': 'part_1_2',  # claw parts the exporter fused to the base
}

# Rigid sub-assemblies the exporter placed wrongly (visuals and mass both float away
# from the arm in the raw export too). Left out entirely until fixed in Onshape.
MISPLACED = {
    'arm_assembly__1_',  # Kraken X60 + 14FB reducer, 0.76 kg, ~0.35 m above the elbow
    'claw_assembled__1_',  # claw linear actuator, ~1.2 m off to the side, no mass
}

PACKAGE = Path(__file__).resolve().parents[1]
GENERATED_XACRO = PACKAGE / 'urdf' / 'main_arm.generated.xacro'
LIMITS_XACRO = PACKAGE / 'urdf' / 'main_arm_limits.computed.xacro'
MANUAL_LIMITS_XACRO = PACKAGE / 'urdf' / 'main_arm_limits.manual.xacro'
ROBOT_XACRO = PACKAGE / 'urdf' / 'main_arm.urdf.xacro'
MESH_DIR = PACKAGE / 'meshes' / 'main_arm'
PACKAGE_MESH_URI = 'package://arm_description/meshes/main_arm'


def origin_matrix(element):
    t = np.eye(4)
    if element is None:
        return t
    t[:3, :3] = Rotation.from_euler(
        'xyz', [float(v) for v in element.get('rpy', '0 0 0').split()]).as_matrix()
    t[:3, 3] = [float(v) for v in element.get('xyz', '0 0 0').split()]
    return t


def onshape_limit(joint):
    """A joint's (lower, upper) from its Onshape mate, or None if it has none.

    Onshape writes unlimited rotations as continuous and unlimited slides as +-10000.
    """
    limit = joint.find('limit')
    if joint.get('type') == 'continuous' or limit is None or limit.get('lower') is None:
        return None
    ends = float(limit.get('lower')), float(limit.get('upper'))
    return None if max(map(abs, ends)) >= 1000 else ends


class Export:
    """The raw export: tree, world poses at the assembled position, bodies."""

    def __init__(self, export_dir):
        self.dir = Path(export_dir).expanduser()
        urdf = next((self.dir / 'urdf').glob('*.urdf'))
        robot = ET.parse(urdf).getroot()
        self.links = {link.get('name'): link for link in robot.findall('link')}
        self.joints = {j.get('name'): j for j in robot.findall('joint')}
        missing = set(KEEP) - set(self.joints)
        if missing:
            raise SystemExit(f'KEEP names joints missing from the export: {missing}')
        self.parent_joint = {}
        children = collections.defaultdict(list)
        for joint in self.joints.values():
            self.parent_joint[joint.find('child').get('link')] = joint
            children[joint.find('parent').get('link')].append(joint)

        roots = [n for n in self.links if n not in self.parent_joint]
        assert len(roots) == 1, roots
        self.root = roots[0]
        self.world = {self.root: np.eye(4)}
        queue = [self.root]
        for name in queue:
            for joint in children[name]:
                child = joint.find('child').get('link')
                self.world[child] = self.world[name] @ origin_matrix(joint.find('origin'))
                queue.append(child)

        self._body = {}
        self.bodies = collections.defaultdict(list)
        for name in self.links:
            self.bodies[self.body_of(name)].append(name)
        # Name of the generated link for each body.
        self.link_name = {
            body: ROOT_NAME if body == self.root
            else KEEP[self.parent_joint[body].get('name')][2]
            for body in self.bodies
        }
        # Each generated link's frame (world pose at the assembled position): its
        # export link's, except the actuator rod's, which sits on its pin.
        self.frame = {body: self.world[body] for body in self.bodies}
        rod = self.body_of(ROD_ON_ARM['pin_link'])
        assert self.link_name[rod] == KEEP[[k for k, v in KEEP.items()
                                            if v[0] == ROD_ON_ARM['joint']][0]][2]
        self.frame[rod] = self.world[ROD_ON_ARM['pin_link']]

    def body_of(self, name):
        """The link (root or child of a kept joint) whose rigid body this link is in."""
        if name not in self._body:
            joint = self.parent_joint.get(name)
            if name in REATTACH:
                self._body[name] = self.body_of(REATTACH[name])
            elif joint is None or joint.get('name') in KEEP:
                self._body[name] = name
            else:
                self._body[name] = self.body_of(joint.find('parent').get('link'))
        return self._body[name]

    def body_named(self, link_name):
        return next(b for b, n in self.link_name.items() if n == link_name)

    def in_body(self, name):
        """Pose of an export link in the frame of its body's generated link."""
        return np.linalg.inv(self.frame[self.body_of(name)]) @ self.world[name]

    def world_axis(self, export_joint):
        joint = self.joints[export_joint]
        axis = np.array([float(v) for v in joint.find('axis').get('xyz').split()])
        return self.world[joint.find('child').get('link')][:3, :3] @ axis

    def generated_joint(self, export_joint):
        """(name, parent body, child body, world axis) of a kept joint in the URDF."""
        name, _, child = KEEP[export_joint]
        if name == ROD_ON_ARM['joint']:
            return (name, self.body_named(ROD_ON_ARM['parent']), self.body_named(child),
                    self.world_axis(ROD_ON_ARM['pin_joint']))
        parent = self.body_of(self.joints[export_joint].find('parent').get('link'))
        return name, parent, self.body_named(child), self.world_axis(export_joint)

    def parent_link(self, export_joint):
        """Generated link name of a kept joint's parent."""
        return self.link_name[self.generated_joint(export_joint)[1]]
