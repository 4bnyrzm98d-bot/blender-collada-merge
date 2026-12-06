# This program is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful, but
# WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTIBILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
# General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program. If not, see <http://www.gnu.org/licenses/>.

"""Automatic test of a repaired model ("Correct" / "To check").

The result is "photographed" from outside with parallel rays and compared
with a reference: the same model united WITHOUT orientation and WITHOUT
removing hidden faces (so nothing visible is missing in it).

* back hit - a ray from outside lands on the back side of a result face, i.e.
  the face shows red in Face Orientation. Two-sided faces (material
  doubleSided, face attribute unite_double_sided; or a coincident reversed
  copy) and the underside of the base (points down on purpose) do not count.
* hole - a ray hits the reference but passes the result (or lands more than
  1 cm deeper): a visible face was deleted.
* back hit from below - a vertical ray from under the model lands on the
  back of a face: the bottom of the model shows red (a passage floor, a
  step or an eave seen from below).
* overlapping faces - two faces in the same plane (or up to 3 cm behind one
  another), pointing the same way, partly on top of each other: the surface
  flickers (z-fighting).

Oblique views come only from above the horizon: from below they enter the
open bottom of a model and see things nobody can see. The bottom itself is
checked with vertical rays from below. A hit counts only when four
rays shifted by 2 cm hit at a similar depth ("solid" view), so views through
hairline cracks between SketchUp faces are ignored. The view directions differ
from the ones the repair uses, so the test does not just confirm itself.

This is the same test as tools/batch_verify.py (metrics *_from_above_solid).
"""

import math

import bmesh
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from .geometry.build import exact_area
from .geometry.overlap import overlapping_faces
from .tags import DOUBLE_SIDED_ATTR

# 24 azimuths x 4 elevations above the horizon + one view from the top
VIEWS = [Vector((math.cos(a), math.sin(a), h)).normalized()
         for a in [k * math.pi / 12 + 0.29 for k in range(24)]
         for h in (0.05, 0.2, 0.45, 1.2)] + [Vector((0.01, 0.0, 1.0))]

VERDICT_CORRECT = "CORRECT"
VERDICT_TO_CHECK = "TO_CHECK"


def _bbox(bm):
    cos = [v.co for v in bm.verts]
    lo = Vector((min(c.x for c in cos), min(c.y for c in cos), min(c.z for c in cos)))
    hi = Vector((max(c.x for c in cos), max(c.y for c in cos), max(c.z for c in cos)))
    return lo, hi


def _position_key(face):
    return frozenset(tuple(round(c, 4) for c in v.co) for v in face.verts)


def topology_counts(bm):
    """Duplicate faces (same vertices), zero-area faces, faces lying on another
    face pointing the same way or up to 3 cm behind one (z-fighting), edges
    whose two faces disagree on winding (invisible, reported only)."""
    keys, dup = set(), 0
    for f in bm.faces:
        k = frozenset(v.index for v in f.verts)
        dup += k in keys
        keys.add(k)
    zero = sum(1 for f in bm.faces if exact_area(f) < 1e-9)
    incons = sum(1 for e in bm.edges if len(e.link_faces) == 2 and not e.is_contiguous)
    overlaps = overlapping_faces(bm, depth=0.03)  # also layers up to 3 cm apart
    return {"duplicate_faces": dup, "zero_area": zero, "inconsistent_edges": incons,
            "overlapping_faces": len(overlaps), "overlap_face_ids": overlaps[:200]}


def verify_bmesh(bm, ref_bm, grid=120, probe=0.02, depth_tol=0.25, progress=None):
    """Compare the result `bm` with the reference `ref_bm` (same coordinates).

    Returns a dict of metrics. `grid` x `grid` rays are cast per view
    (97 views); 120 is what the batch tests used.
    """
    bm.faces.ensure_lookup_table()
    bm.normal_update()
    ref_bm.normal_update()
    bvh = BVHTree.FromBMesh(bm)
    rbvh = BVHTree.FromBMesh(ref_bm)
    lo, hi = _bbox(ref_bm)
    center, size = (lo + hi) / 2, max((hi - lo).length, 1e-3)
    far = size * 4.0

    by_pos = {}
    for f in bm.faces:
        by_pos.setdefault(_position_key(f), []).append(f.index)
    two_sided = {i for group in by_pos.values() if len(group) > 1 for i in group}
    # faces shown from both sides by their material (glTF doubleSided)
    ds = bm.faces.layers.int.get(DOUBLE_SIDED_ATTR)
    if ds is not None:
        two_sided |= {f.index for f in bm.faces if f[ds]}
    base = {f.index for f in bm.faces
            if f.normal.z < -0.999 and all(abs(v.co.z - lo.z) < 0.02 for v in f.verts)}
    normals = [f.normal.copy() for f in bm.faces]

    def solid(tree, origin, d, u, w, dist):
        ok = 0
        for off in (u * probe, -u * probe, w * probe, -w * probe):
            hit = tree.ray_cast(origin + off, -d, far)
            if hit[0] is not None and abs(hit[3] - dist) < depth_tol:
                ok += 1
        return ok >= 3

    rays_hit = back = back_base = holes = 0
    back_faces, front_faces, hole_faces = {}, {}, {}
    step = 1.0 / grid
    for n, d in enumerate(VIEWS):
        cam = center + d * size * 2.0
        u = d.orthogonal().normalized()
        w = d.cross(u).normalized()
        nd = -d
        for a in range(grid):
            ua = cam + u * (((a + 0.5) * step - 0.5) * size)
            for b in range(grid):
                o = ua + w * (((b + 0.5) * step - 0.5) * size)
                _loc, _n, idx, dist = bvh.ray_cast(o, nd, far)
                _rloc, _rn, ridx, rdist = rbvh.ray_cast(o, nd, far)
                if ridx is not None and (idx is None or dist - rdist > 0.01):
                    if solid(rbvh, o, d, u, w, rdist):
                        holes += 1
                        hole_faces[ridx] = hole_faces.get(ridx, 0) + 1
                if idx is None:
                    continue
                rays_hit += 1
                if normals[idx].dot(d) >= 0.0:
                    front_faces[idx] = front_faces.get(idx, 0) + 1
                elif idx not in two_sided and solid(bvh, o, d, u, w, dist):
                    if idx in base:
                        back_base += 1
                    else:
                        back += 1
                        back_faces[idx] = back_faces.get(idx, 0) + 1
        if progress is not None:
            progress(0.95 * (n + 1) / len(VIEWS))

    # Straight from below: the bottom of the model must not show the back of
    # a face (a floor of a passage, a step, an eave without a soffit).
    up = Vector((0.0, 0.0, 1.0))
    bottom, bottom_faces = 0, {}
    ub, wb = Vector((1.0, 0.0, 0.0)), Vector((0.0, 1.0, 0.0))
    for a in range(grid):
        x = lo.x + (hi.x - lo.x) * (a + 0.5) / grid
        for b in range(grid):
            o = Vector((x, lo.y + (hi.y - lo.y) * (b + 0.5) / grid, lo.z - 1.0))
            _loc, _n, idx, dist = bvh.ray_cast(o, up, far)
            if idx is None or normals[idx].z <= 0.0 or idx in two_sided:
                continue
            if solid(bvh, o, -up, ub, wb, dist):
                bottom += 1
                bottom_faces[idx] = bottom_faces.get(idx, 0) + 1
    if progress is not None:
        progress(1.0)

    worst = sorted(back_faces.items(), key=lambda x: -x[1])
    ref_bm.faces.ensure_lookup_table()
    ref_faces = ref_bm.faces
    metrics = {
        "rays_hit": rays_hit,
        "back_hits": back,
        "back_hits_base": back_base,
        "faces_seen_back": len(back_faces),
        "bottom_back_hits": bottom,
        "faces_seen_back_below": len(bottom_faces),
        "hole_rays": holes,
        "faces_missing": len(hole_faces),
        "max_back_one_face": worst[0][1] if worst else 0,
        "back_face_ids": ([i for i, _c in worst[:200]] +
                          [i for i in sorted(bottom_faces, key=lambda i: -bottom_faces[i])
                           if i not in back_faces][:100]),
        "worst_back": [{"face": i, "hits": c, "front": front_faces.get(i, 0),
                        "area": round(bm.faces[i].calc_area(), 4)} for i, c in worst[:5]],
        # faces of the reference that the result lost (where to look)
        "missing": [{"center": [round(x, 3) for x in ref_faces[i].calc_center_median()],
                     "normal": [round(x, 3) for x in ref_faces[i].normal],
                     "area": round(ref_faces[i].calc_area(), 4), "rays": c}
                    for i, c in sorted(hole_faces.items(), key=lambda x: -x[1])[:10]],
        "grid": grid,
    }
    metrics.update(topology_counts(bm))
    metrics["back_face_ids"] += [i for i in metrics["overlap_face_ids"]
                                 if i not in set(metrics["back_face_ids"])][:100]
    return metrics


def mesh_bmesh(mesh):
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    return bm


def judge(metrics, max_back_hits=0, max_holes=0, max_bottom_hits=0, allow_inconsistent=True):
    """(verdict, reasons) from the metrics of verify_bmesh.

    Strict by default: on the 146 test houses every model with even one
    solid back hit or hole ray turned out to have a real (if small) defect in
    nearly all cases, so 0 / 0 matches a manual review best. No duplicate and
    no zero-area faces either. Inconsistent edges are invisible and only
    reported.
    """
    reasons = []
    if metrics["back_hits"] > max_back_hits:
        reasons.append(f"{metrics['back_hits']} back hits on {metrics['faces_seen_back']} face(s)")
    if metrics.get("bottom_back_hits", 0) > max_bottom_hits:
        reasons.append(f"{metrics['bottom_back_hits']} back hits from below on "
                       f"{metrics['faces_seen_back_below']} face(s)")
    if metrics["hole_rays"] > max_holes:
        reasons.append(f"{metrics['hole_rays']} hole rays ({metrics['faces_missing']} missing face(s))")
    if metrics["duplicate_faces"]:
        reasons.append(f"{metrics['duplicate_faces']} duplicate face(s)")
    if metrics.get("overlapping_faces"):
        reasons.append(f"{metrics['overlapping_faces']} face(s) lying on another face (z-fighting)")
    if metrics["zero_area"]:
        reasons.append(f"{metrics['zero_area']} zero-area face(s)")
    if not allow_inconsistent and metrics["inconsistent_edges"]:
        reasons.append(f"{metrics['inconsistent_edges']} inconsistent edge(s)")
    return (VERDICT_TO_CHECK if reasons else VERDICT_CORRECT), reasons
