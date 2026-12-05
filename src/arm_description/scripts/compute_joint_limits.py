# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "scipy", "mujoco"]
# ///
"""Compute the arm's joint limits from its collision model.

    uv run src/arm_description/scripts/compute_joint_limits.py ~/Documents/main_arm_assembly

Reads the geometry written by simplify_onshape_export.py (which also runs this at the
end) and writes urdf/main_arm_limits.computed.xacro, and fills in the shoulder
actuator's fit in urdf/main_arm.generated.xacro. urdf/main_arm.urdf.xacro can include
urdf/main_arm_limits.manual.xacro instead, which this never touches.

How a limit is found:
  * Hard stops: each joint is swept until the two links it connects collide. That
    contact depends on that joint alone, so the limit holds in every pose.
  * Joints with no hard stop whose links still collide further along (OUTER_BOUND_OVER)
    get an outer bound from a grid search over the joints that matter.
  * Onshape mate limits, on the joint or on the drive moving it, win where tighter.
Contacts that depend on several joints are left to runtime collision checking
(MoveIt, MuJoCo).

The raw export is needed for the Onshape mate limits and the actuator loop geometry.
"""

import argparse
import itertools
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

from onshape_export import (
    FIT_BEGIN, FIT_END, GENERATED_XACRO, KEEP, LIMITS_XACRO, MESH_DIR, MIMIC,
    PACKAGE_MESH_URI, PASSIVE, ROD_ON_ARM, Export, actuator_fit_xml, onshape_limit)

# Links joined by the shoulder actuator's loop: the rod touches the upper arm at its pin
# and slides in the cylinder (its stroke ends are found from the loop instead), so these
# never count as colliding.
LOOP_PAIRS = {frozenset({'upper_arm_link', 'actuator_rod_link'}),
              frozenset({'actuator_cylinder_link', 'actuator_rod_link'})}

# Extra links whose pose also depends only on a joint (the actuator follows the shoulder).
STOP_LINKS_EXTRA = {'shoulder_pitch': {'actuator_cylinder_link', 'actuator_rod_link'}}
# Joints with no hard stop whose links still collide further along: their limit is the
# widest range collision-free for SOME position of these other joints, from a grid search
# (an outer bound: it never forbids a reachable pose; runtime checking does the rest).
OUTER_BOUND_OVER = {'wrist_pitch': ('wrist_roll', 'gripper')}
OUTER_GRID_STEP = {'revolute': np.radians(2), 'roll': np.radians(5), 'prismatic_samples': 3}

# Joints whose travel is also bounded by a drive's stroke in the export:
# joint -> (export joint with the stroke limits, sign relating the two).
STROKE_BOUND = {'gripper': ('slider_1_1', -1)}  # the claw's 100 mm lead screw

PENETRATION = 0.001  # m; hulls overlapping less than this (flush parts) are not a collision
LIMIT_MARGIN = {'revolute': np.radians(2.0), 'prismatic': 0.002}
SWEEP_STEP_REACH = {'revolute': (np.radians(1), np.pi), 'prismatic': (0.0005, 0.15)}


def mujoco_urdf(generated_xacro, mesh_dir):
    """The generated geometry as a plain URDF MuJoCo can load: collision only, every
    joint unlimited (the sweeps set positions directly)."""
    xacro_ns = '{http://www.ros.org/wiki/xacro}'
    robot = ET.parse(generated_xacro).getroot()
    kinds = {name: kind for name, kind, _ in KEEP.values()}
    for link in robot.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    for joint in robot.findall('joint'):
        kind = kinds[joint.get('name')]
        joint.set('type', 'continuous' if kind == 'revolute' else 'prismatic')
        for child in list(joint):
            if child.tag.startswith(xacro_ns) or child.tag in ('limit', 'mimic'):
                joint.remove(child)
        ET.SubElement(joint, 'limit', lower='-1', upper='1', effort='1', velocity='1')
    for child in list(robot):
        if child.tag == 'material' or child.tag.startswith(xacro_ns):
            robot.remove(child)
    text = ET.tostring(robot, encoding='unicode')
    text = text.replace(f'{PACKAGE_MESH_URI}/collision/', '')
    text = re.sub(r'<robot[^>]*>', (
        '<robot name="main_arm"><mujoco><compiler meshdir="'
        f'{mesh_dir / "collision"}" strippath="true" fusestatic="false"'
        ' discardvisual="false" balanceinertia="true"/></mujoco>'), text, count=1)
    return text


class Sweeper:
    """Loads the collision model in MuJoCo and moves joints until parts collide."""

    def __init__(self, export, generated_xacro, mesh_dir):
        import mujoco
        self.mujoco = mujoco
        self.model = mujoco.MjModel.from_xml_string(mujoco_urdf(generated_xacro, mesh_dir))
        self.model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_FILTERPARENT
        self.data = mujoco.MjData(self.model)
        self.contype = self.model.geom_contype.copy()
        self.conaffinity = self.model.geom_conaffinity.copy()
        self.ignored = self.contacts()  # parts that touch when assembled (pins in bores)

        # The actuator loop. The rod hangs on its pin (its link's origin); the loop is
        # closed when the pin is on the cylinder's slide line and the rod is parallel
        # to it. The slide line in the cylinder's frame, and its direction in the rod's:
        cylinder = np.linalg.inv(export.frame[export.body_named('actuator_cylinder_link')])
        rod = np.linalg.inv(export.frame[export.body_named('actuator_rod_link')])
        slide = export.world_axis(ROD_ON_ARM['stroke_joint'])
        pin = export.world[ROD_ON_ARM['pin_link']][:3, 3]
        self.line_point = (cylinder @ np.append(pin, 1))[:3]
        self.line_cylinder = cylinder[:3, :3] @ slide
        self.line_rod = rod[:3, :3] @ slide

    def contacts(self, links=None):
        """Overlapping part pairs, optionally only those where both parts are in links."""
        self.mujoco.mj_forward(self.model, self.data)
        pairs = set()
        for c in self.data.contact[:self.data.ncon]:
            if c.dist >= -PENETRATION:
                continue
            names = {self.model.body(self.model.geom_bodyid[g]).name for g in (c.geom1, c.geom2)}
            if names in LOOP_PAIRS or (links is not None and not names <= links):
                continue
            pairs.add((min(c.geom1, c.geom2), max(c.geom1, c.geom2)))
        return pairs

    def collides(self, links):
        return bool(self.contacts(links) - self.ignored)

    def only(self, links):
        """Turn off collision for parts outside links (a large speed-up); None: all on."""
        names = [self.model.body(b).name for b in self.model.geom_bodyid]
        keep = np.array([links is None or n in links for n in names])
        self.model.geom_contype[:] = np.where(keep, self.contype, 0)
        self.model.geom_conaffinity[:] = np.where(keep, self.conaffinity, 0)

    def subtree(self, link):
        """link and every link below it."""
        root = self.model.body(link).id
        out = set()
        for b in range(self.model.nbody):
            a = b
            while a not in (0, root):
                a = self.model.body_parentid[a]
            if a == root:
                out.add(self.model.body(b).name)
        return out

    def set(self, values):
        self.data.qpos[:] = 0
        for name, value in values.items():
            self.data.qpos[self.model.joint(name).qposadr[0]] = value

    def actuator_values(self, shoulder, pivots):
        return {'shoulder_pitch': shoulder, 'shoulder_actuator_pivot': pivots[0],
                'shoulder_actuator_rod_pivot': pivots[1]}

    def loop_gap(self, shoulder, pivots):
        """How far the loop is from closed (m), and the actuator's extension (m, from
        the assembled position, positive along the export's slide axis)."""
        self.set(self.actuator_values(shoulder, pivots))
        self.mujoco.mj_kinematics(self.model, self.data)
        cylinder = self.data.body('actuator_cylinder_link')
        rod = self.data.body('actuator_rod_link')
        direction = cylinder.xmat.reshape(3, 3) @ self.line_cylinder
        offset = rod.xpos - (cylinder.xpos + cylinder.xmat.reshape(3, 3) @ self.line_point)
        extension = offset @ direction
        residual = np.concatenate([
            offset - extension * direction,  # pin off the slide line
            (rod.xmat.reshape(3, 3) @ self.line_rod - direction) * 0.3,  # rod not parallel
        ])
        return residual, extension

    def close_actuator_loop(self, shoulder, guess=(0.0, 0.0)):
        """Cylinder and rod pivot angles that close the loop at this shoulder angle:
        (pivots, gap left (m), extension (m))."""
        result = least_squares(lambda x: self.loop_gap(shoulder, x)[0], guess)
        residual, extension = self.loop_gap(shoulder, result.x)
        return result.x, np.linalg.norm(residual), extension

    def sweep(self, joint, kind, links, stroke=None):
        """Furthest position reachable from 0 in each direction before two parts of
        links collide, as [(position, reason), ...]; position None if nothing stops it.
        With stroke, the shoulder: the actuator follows and its stroke also stops it."""
        step, reach = SWEEP_STEP_REACH[kind]
        self.only(links)
        found = []
        for direction in (-1, 1):
            last, reason, guess = 0.0, None, (0.0, 0.0)
            for q in np.arange(step, reach + step / 2, step) * direction:
                values = {joint: q}
                if stroke:
                    guess, err, extension = self.close_actuator_loop(q, guess)
                    if err > 1e-3 or not stroke[0] <= extension <= stroke[1]:
                        reason = 'actuator stroke'
                        break
                    values = self.actuator_values(q, guess)
                self.set(values)
                if self.collides(links):
                    reason = 'hard stop'
                    break
                last = q
            found.append((last if reason else None, reason))
        self.only(None)
        return found

    def outer_bound(self, joint, vary, links):
        """Widest range of joint, from 0, that is collision-free for some value of the
        joints in vary (name -> values), keeping to the collision-free region that
        contains the home pose. Returns (lower, upper) with None for no limit, and the
        free map (joint angle x first varied joint) for reporting."""
        self.only(links)
        angles = np.arange(-np.pi, np.pi, OUTER_GRID_STEP['revolute'])
        (first, first_values), *others = vary.items()
        free = np.zeros((len(angles), len(first_values)), bool)
        for i, q in enumerate(angles):
            for k, v in enumerate(first_values):
                for rest in itertools.product(*(values for _, values in others)):
                    self.set({joint: q, first: v, **dict(zip((n for n, _ in others), rest))})
                    if not self.collides(links):
                        free[i, k] = True
                        break
        self.only(None)
        home = (int(np.argmin(np.abs(angles))), int(np.argmin(np.abs(first_values))))
        if not free[home]:
            raise SystemExit(f'{joint}: home pose collides; check the ignored part pairs')
        # Flood fill the free cells connected to home (both axes wrap round).
        seen, todo = {home}, [home]
        wrap_first = np.ptp(first_values) + np.diff(first_values[:2])[0] >= 2 * np.pi - 1e-6
        while todo:
            i, k = todo.pop()
            for di, dk in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ni, nk = (i + di) % len(angles), k + dk
                if wrap_first:
                    nk %= len(first_values)
                if 0 <= nk < len(first_values) and free[ni, nk] and (ni, nk) not in seen:
                    seen.add((ni, nk))
                    todo.append((ni, nk))
        covered = {i for i, _ in seen}
        if len(covered) == len(angles):
            return (None, None), (angles, first_values, free)
        ends = []
        for direction in (-1, 1):
            i = home[0]
            while (i + direction) % len(angles) in covered:
                i += direction
            ends.append(angles[home[0]] + (i - home[0]) * OUTER_GRID_STEP['revolute'])
        return tuple(ends), (angles, first_values, free)


def compute(export, generated_xacro=GENERATED_XACRO, mesh_dir=MESH_DIR):
    """Limits (lower, upper) in rad or m per joint, None for none; and a report."""
    sweeper = Sweeper(export, generated_xacro, mesh_dir)
    stroke = onshape_limit(export.joints[ROD_ON_ARM['stroke_joint']])
    by_name = {v[0]: (k, v[1], v[2]) for k, v in KEEP.items()}
    limits, report = {}, {}

    def finish(name, lower, upper, sources):
        """Apply the safety margin and Onshape limits; record the limit."""
        export_name, kind, _ = by_name[name]
        margin = LIMIT_MARGIN[kind]
        lower = None if lower is None else min(lower + margin, 0.0)
        upper = None if upper is None else max(upper - margin, 0.0)
        # Onshape mate limits, on the joint itself or on the drive that moves it: the
        # tighter of these and the swept limit wins.
        bounds = [(export_name, 1, 'onshape mate limit')]
        if name in STROKE_BOUND:
            bounds.append((*STROKE_BOUND[name], 'drive stroke'))
        for export_joint, sign, label in bounds:
            ends = onshape_limit(export.joints[export_joint])
            if ends is None:
                continue
            ends = sorted(sign * v for v in ends)
            if lower is None or ends[0] > lower:
                lower, sources[0] = ends[0], label
            if upper is None or ends[1] < upper:
                upper, sources[1] = ends[1], label
        if lower is None and upper is None and kind == 'revolute':
            limits[name] = None
            report[name] = 'nothing stops it in a full turn, no onshape limit -> continuous'
            return
        reach = SWEEP_STEP_REACH[kind][1]  # a free end: as far as was swept
        lower = -reach if lower is None else lower
        upper = reach if upper is None else upper
        limits[name] = (lower, upper)
        scale, unit = (np.degrees(1), 'deg') if kind == 'revolute' else (1000, 'mm')
        report[name] = (f'{lower * scale:7.1f} {unit} ({sources[0] or "free"}) .. '
                        f'{upper * scale:7.1f} {unit} ({sources[1] or "free"})')

    later = []
    for export_name, (name, kind, child) in KEEP.items():
        if name in PASSIVE:
            continue
        links = {export.parent_link(export_name), child} | STOP_LINKS_EXTRA.get(name, set())
        (lower, lower_why), (upper, upper_why) = sweeper.sweep(
            name, kind, links, stroke=stroke if name == 'shoulder_pitch' else None)
        if name in OUTER_BOUND_OVER and lower is None and upper is None:
            later.append((export_name, name, child))
            continue
        finish(name, lower, upper, [lower_why, upper_why])

    # Outer bounds, once the limits of the joints they vary over are known.
    for export_name, name, child in later:
        vary = {}
        for other in OUTER_BOUND_OVER[name]:
            if limits[other] is None:  # continuous
                vary[other] = np.arange(0, 2 * np.pi, OUTER_GRID_STEP['roll'])
            elif by_name[other][1] == 'revolute':
                vary[other] = np.arange(*limits[other], OUTER_GRID_STEP['roll'])
            else:
                vary[other] = np.linspace(*limits[other], OUTER_GRID_STEP['prismatic_samples'])
        (lower, upper), (angles, first_values, free) = sweeper.outer_bound(
            name, vary, {export.parent_link(export_name)} | sweeper.subtree(child))
        finish(name, lower, upper, ['outer bound' if v is not None else None
                                    for v in (lower, upper)])
        # How the limit varies with the first varied joint, for the report.
        first = next(iter(vary))
        home = int(np.argmin(np.abs(angles)))
        rows = []
        for k in range(0, len(first_values), max(1, len(first_values) // 12)):
            lo = hi = home
            while lo - 1 >= 0 and free[lo - 1, k]:
                lo -= 1
            while hi + 1 < len(angles) and free[hi + 1, k]:
                hi += 1
            rows.append(f'{first} {np.degrees(first_values[k]):6.1f} deg: '
                        f'{np.degrees(angles[lo]):7.1f} .. {np.degrees(angles[hi]):7.1f} deg'
                        if free[home, k] else
                        f'{first} {np.degrees(first_values[k]):6.1f} deg: home collides')
        report[name] += ('\n  collision-free at fixed ' + first + ':\n    '
                         + '\n    '.join(rows))

    mimic = fit_mimic(sweeper, limits, report)
    return limits, report, mimic, len(sweeper.ignored)


def fit_mimic(sweeper, limits, report):
    """Straight-line fits of the actuator pivots against the shoulder (URDF <mimic> is
    linear): {joint: (multiplier, offset rad)}. Also sets their limits and reports
    how far the fit is from the exact loop, and the actuator extension the shoulder
    needs (for its controller). The pivots' limits follow from the fit and the
    shoulder's limits (see joint_limit_xml in simplify_onshape_export.py)."""
    shoulders = np.linspace(*limits['shoulder_pitch'], 64)
    pivots, extensions, guess = [], [], (0.0, 0.0)
    for q in shoulders[np.argsort(np.abs(shoulders))]:  # outward from home
        guess, _, extension = sweeper.close_actuator_loop(q, guess)
        pivots.append(guess)
        extensions.append(extension)
    order = np.argsort(np.abs(shoulders))
    shoulders = shoulders[order]
    pivots, extensions = np.array(pivots), np.array(extensions)
    mimic = {}
    names = ['shoulder_actuator_pivot', 'shoulder_actuator_rod_pivot']
    for i, name in enumerate(names):
        assert MIMIC[name] == 'shoulder_pitch'
        multiplier, offset = np.polyfit(shoulders, pivots[:, i], 1)
        mimic[name] = (multiplier, offset)
    # What the fit costs: how far the rod ends up off the cylinder's line.
    gaps = [sweeper.loop_gap(q, [m * q + o for m, o in mimic.values()])[0][:3]
            for q in shoulders]
    worst = max(np.linalg.norm(g) for g in gaps)
    errors = [np.degrees(np.abs(np.polyval(mimic[n], shoulders) - pivots[:, i])).max()
              for i, n in enumerate(names)]
    for name, error in zip(names, errors):
        report[name] = (f'follows shoulder_pitch: x{mimic[name][0]:.4f} '
                        f'{np.degrees(mimic[name][1]):+.2f} deg (straight-line fit, off the '
                        f'exact loop by <= {error:.2f} deg)')
    poly = np.polyfit(shoulders, extensions, 3)
    report['shoulder_actuator_rod_pivot'] += (
        f'\nrod at most {worst * 1000:.1f} mm off the cylinder line over the shoulder range'
        '\nactuator extension (mm, from the CAD pose) for shoulder q (rad): '
        + ' '.join(f'{c * 1000:+.2f}*q^{3 - i}' if i < 3 else f'{c * 1000:+.2f}'
                   for i, c in enumerate(poly)))
    return mimic


def write_limits(limits, report, path=LIMITS_XACRO, note=''):
    """The computed limits as xacro properties: degrees / mm, ${None} for no limit."""
    kinds = {name: kind for name, kind, _ in KEEP.values()}
    out = [
        '<?xml version="1.0"?>',
        '<!-- Generated by scripts/compute_joint_limits.py. Do not edit.',
        '     Joint limits: degrees for rotating joints, mm for sliding ones; ${None} means',
        '     no limit (continuous).' + note + ' main_arm.urdf.xacro includes this file or',
        '     main_arm_limits.manual.xacro, where you set your own. -->',
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
    ]
    for name, kind, _ in KEEP.values():
        if name in MIMIC:
            continue
        scale = np.degrees(1) if kinds[name] == 'revolute' else 1000
        values = (('${None}',) * 2 if limits.get(name) is None
                  else tuple(f'{v * scale:.1f}' for v in limits[name]))
        comment = report.get(name, '').replace('--', '-').replace('\n', '\n       ')
        out += [
            f'  <!-- {name}: {comment} -->' if comment else f'  <!-- {name} -->',
            f'  <xacro:property name="{name}_min" value="{values[0]}"/>',
            f'  <xacro:property name="{name}_max" value="{values[1]}"/>',
        ]
    path.write_text('\n'.join(out + ['</robot>']) + '\n')


def write_actuator_fit(mimic, report, path=GENERATED_XACRO):
    """Fill in the shoulder actuator's fit in main_arm.generated.xacro."""
    text = path.read_text()
    start, end = text.index(FIT_BEGIN), text.index(FIT_END) + len(FIT_END)
    path.write_text(text[:start] + '\n'.join(actuator_fit_xml(mimic, report)) + text[end:])


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('export_dir', help='unzipped Onshape export (has urdf/ and meshes/)')
    args = parser.parse_args()
    run(Export(args.export_dir))


def run(export):
    limits, report, mimic, ignored = compute(export)
    print(f'joint limits ({ignored} part pairs touch when assembled and are ignored):')
    for name, text in report.items():
        print(f'  {name:28s} {text}'.replace('\n', '\n' + ' ' * 31))
    write_limits(limits, report)
    write_actuator_fit(mimic, report)
    print(f'wrote {LIMITS_XACRO}; filled in the shoulder actuator fit in {GENERATED_XACRO}')


if __name__ == '__main__':
    main()
