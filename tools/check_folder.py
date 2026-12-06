# Check a folder of house models (.dae and .blend) with the Unite Model add-on
# and export the correct ones as GLB. Runs in background Blender processes;
# never inside the user's open Blender session.
#
#   blender --background --factory-startup --python check_folder.py -- \
#       --plugin <unite_model folder> --input <models folder> --output <Correct folder> \
#       [--to-check <folder>] [--workers 4] [--known <folder of models done before>] \
#       [--report <folder>] [--blend-mode file|collections]
#
# The launcher lists the models, starts --workers background Blenders, waits
# and writes report.csv + summary.json into --report (default: --output).
# Every model: import (.dae through Collada Support; .blend opened, its mesh
# objects joined into one model) -> repair + test (panel defaults) -> GLB
# into --output/<subfolder>/<name>.glb when Correct, or into --to-check when
# given. Of several files of one model (same name in one folder) one format
# is taken: .dae, then .blend, .fbx, .obj; .skp is reported as unsupported.
# A .blend shows its visible meshes with modifiers applied (Boolean cutters
# and hidden helpers stay out). Files identical to one under --known are
# marked in the report. Folder names lose leading/trailing spaces in the
# output.
# Nothing in the source folders is changed.

import argparse
import hashlib
import glob
import json
import os
import subprocess
import sys
import time
import traceback

MODEL_EXT = (".dae", ".zae", ".blend", ".fbx", ".obj")
PREFERENCE = {".dae": 0, ".zae": 0, ".blend": 1, ".fbx": 2, ".obj": 3}   # one format per model


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--plugin", required=True)
    p.add_argument("--input", required=True)
    p.add_argument("--output", required=True)
    p.add_argument("--to-check", default="")
    p.add_argument("--report", default="")
    p.add_argument("--known", default="")
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--blend-mode", choices=("file", "collections"), default="file")
    p.add_argument("--worker-list", default="")      # internal: worker mode
    p.add_argument("--worker-out", default="")
    return p.parse_args(argv)


def sha1(path):
    h = hashlib.sha1()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def list_models(root, skipped=None):
    """Model files under `root`. Of several files of one model (same name in
    one folder) only the preferred format is taken: .dae, .blend, .fbx, .obj.
    Other formats (.skp ...) and the alternatives go to `skipped`."""
    files = []
    for dirpath, _dirs, names in os.walk(root):
        best = {}
        for n in names:
            stem, ext = os.path.splitext(n)
            ext = ext.lower()
            if ext not in PREFERENCE:
                if skipped is not None and ext in (".skp", ".3ds", ".stl", ".ply", ".gltf", ".glb"):
                    skipped.append((os.path.join(dirpath, n), "unsupported format"))
                continue
            key = stem.lower()
            if key not in best or PREFERENCE[ext] < PREFERENCE[os.path.splitext(best[key])[1].lower()]:
                if key in best and skipped is not None:
                    skipped.append((os.path.join(dirpath, best[key]), "another format of the same model"))
                best[key] = n
            elif skipped is not None:
                skipped.append((os.path.join(dirpath, n), "another format of the same model"))
        files += [os.path.join(dirpath, n) for n in best.values()]
    return sorted(files)


def out_rel(rel):
    """Relative output path: folder names without leading/trailing spaces."""
    parts = rel.replace("\\", "/").split("/")
    return os.path.join(*[p.strip() for p in parts])


# ---------------------------------------------------------------- launcher

def launch(a):
    import bpy  # noqa: F401  (the launcher runs in Blender too: bpy.app.binary_path)
    report = a.report or a.output
    os.makedirs(report, exist_ok=True)
    skipped = []
    files = list_models(a.input, skipped)
    known = {}
    if a.known and os.path.isdir(a.known):
        for kp in list_models(a.known):
            known.setdefault(sha1(kp), os.path.relpath(kp, a.known))
    work = os.path.join(report, "_work")
    os.makedirs(work, exist_ok=True)
    n = max(1, min(a.workers, len(files)))
    big_first = sorted(files, key=lambda f: -os.path.getsize(f))  # balance the workers
    for f in glob.glob(os.path.join(work, "*")):
        os.remove(f)

    def start(i, part, run):
        lst = os.path.join(work, f"list_{i}_{run}.txt")
        out = os.path.join(work, f"out_{i}_{run}.jsonl")
        with open(lst, "w", encoding="utf-8") as fh:
            fh.write("\n".join(part))
        cmd = [bpy.app.binary_path, "--background", "--factory-startup", "--python", os.path.abspath(__file__), "--",
               "--plugin", a.plugin, "--input", a.input, "--output", a.output, "--to-check", a.to_check,
               "--blend-mode", a.blend_mode, "--worker-list", lst, "--worker-out", out]
        log = open(os.path.join(work, f"log_{i}_{run}.txt"), "w")
        return {"proc": subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT),
                "out": out, "files": part, "i": i, "run": run}

    procs = [start(i, big_first[i::n], 0) for i in range(n)]
    every = list(procs)
    crashes = {}                       # file -> number of worker crashes on it
    rows_crash = []
    t0 = time.time()
    while procs:
        for w in list(procs):
            if w["proc"].poll() is None or w.get("handled"):
                continue
            w["handled"] = True
            done = set()
            if os.path.exists(w["out"]):
                done = {json.loads(l)["file"] for l in open(w["out"], encoding="utf-8") if l.strip()}
            rest = [f for f in w["files"] if os.path.relpath(f, a.input).replace("\\", "/") not in done]
            if not rest:
                continue
            # Blender itself crashed (the worker never got past this file):
            # retry it once in a fresh process, then report it and go on.
            bad = rest[0]
            crashes[bad] = crashes.get(bad, 0) + 1
            if crashes[bad] >= 2:
                rel = os.path.relpath(bad, a.input).replace("\\", "/")
                rows_crash.append({"file": rel, "kind": os.path.splitext(bad)[1].lstrip(".").lower(),
                                   "sha1": sha1(bad), "status": "error",
                                   "error": f"Blender crashed twice (exit code {w['proc'].returncode})"})
                rest = rest[1:]
            if rest:
                nw = start(w["i"], rest, w["run"] + 1)
                procs.append(nw)
                every.append(nw)
        done_n = sum(_count(w["out"]) for w in every) + len(rows_crash)
        print(f"[check_folder] {done_n}/{len(files)} models, {time.time() - t0:.0f} s", flush=True)
        if any(w["proc"].poll() is None for w in procs):
            time.sleep(15)
        procs = [w for w in procs if not w.get("handled")]
    rows = list(rows_crash)
    for w in every:
        if os.path.exists(w["out"]):
            rows += [json.loads(l) for l in open(w["out"], encoding="utf-8") if l.strip()]
    for r in rows:
        r["known_as"] = known.get(r.get("sha1"), "")
    write_report(rows, report, files, time.time() - t0, skipped, a.input)


def _count(path):
    if not os.path.exists(path):
        return 0
    with open(path, encoding="utf-8") as fh:
        return sum(1 for l in fh if l.strip())


COLUMNS = ["file", "kind", "status", "verdict", "reason", "known_as", "glb", "objects_in", "tris_in", "tris_out",
           "back_hits", "bottom_back_hits", "hole_rays", "overlapping_faces", "flipped", "unrelated_parts",
           "overlap_faces_fixed", "open_undersides", "two_sided_faces", "holes_filled", "gaps_closed",
           "import_s", "repair_s", "test_s", "total_s", "error"]


def write_report(rows, report, files, seconds, skipped=(), root=""):
    import csv
    rows.sort(key=lambda r: r["file"])
    with open(os.path.join(report, "report.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=COLUMNS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in COLUMNS})
    summary = {
        "models": len(files), "processed": len(rows), "seconds": round(seconds, 1),
        "correct": sum(1 for r in rows if r.get("verdict") == "CORRECT"),
        "to_check": sum(1 for r in rows if r.get("verdict") == "TO_CHECK"),
        "errors": [[r["file"], r.get("error", "")[-200:]] for r in rows if r.get("status") != "ok"],
        "known": sum(1 for r in rows if r.get("known_as")),
        "to_check_list": [[r["file"], r.get("reason", "")] for r in rows if r.get("verdict") == "TO_CHECK"],
        "skipped": [[os.path.relpath(p, root) if root else p, why] for p, why in skipped],
    }
    with open(os.path.join(report, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, ensure_ascii=False, indent=1)
    print("[check_folder] done:", json.dumps({k: v for k, v in summary.items() if not isinstance(v, list)}), flush=True)


# ---------------------------------------------------------------- worker

def load_plugin(path):
    import importlib.util
    d = path if os.path.isdir(path) else os.path.dirname(path)
    spec = importlib.util.spec_from_file_location("unite_model", os.path.join(d, "__init__.py"),
                                                  submodule_search_locations=[d])
    mod = importlib.util.module_from_spec(spec)
    sys.modules["unite_model"] = mod
    spec.loader.exec_module(mod)
    mod.register()
    return mod


def blend_models(bpy, mode):
    """Model collections for the opened .blend: all its mesh objects in one
    new collection (mode 'file'), or one per top-level collection with meshes
    ('collections'). Objects are linked, not moved; the file is never saved."""
    scene = bpy.context.scene
    groups = []
    if mode == "collections":
        for top in scene.collection.children:
            meshes = [o for o in top.all_objects if o.type == 'MESH']
            if meshes:
                groups.append((top.name, meshes))
        loose = [o for o in scene.collection.objects if o.type == 'MESH']
        if loose:
            groups.append(("loose", loose))
    else:
        meshes = [o for o in scene.objects if o.type == 'MESH']
        if meshes:
            groups.append((None, meshes))
    # what the file shows: hidden helpers (Boolean cutters, reference planes)
    # stay out; the plug-in also drops Boolean operands and applies modifiers
    groups = [(n, [o for o in ms if o.visible_get() and not o.hide_render]) for n, ms in groups]
    groups = [(n, ms) for n, ms in groups if ms]
    out = []
    for name, meshes in groups:
        coll = bpy.data.collections.new(name or "model")
        scene.collection.children.link(coll)
        for o in meshes:
            coll.objects.link(o)
        out.append((name, coll))
    return out


def worker(a):
    import bpy
    import addon_utils
    addon_utils.enable("bl_ext.blender_org.collada_support", default_set=False)
    mod = load_plugin(a.plugin)
    from unite_model.batch import remove_collection
    files = [l.strip() for l in open(a.worker_list, encoding="utf-8") if l.strip()]
    with open(a.worker_out, "a", encoding="utf-8") as fh:
        for fp in files:
            rel = os.path.relpath(fp, a.input)
            kind = os.path.splitext(fp)[1].lower().lstrip(".")
            base = {"file": rel.replace("\\", "/"), "kind": kind, "sha1": sha1(fp)}
            t0 = time.perf_counter()
            try:
                if kind == "blend":
                    bpy.ops.wm.open_mainfile(filepath=fp, load_ui=False)
                    t = time.perf_counter() - t0
                    models = blend_models(bpy, a.blend_mode)
                    if not models:
                        raise RuntimeError("no mesh objects in the .blend")
                    for name, coll in models:
                        rec = dict(base, part=name or "")
                        coll["unite_source"] = fp
                        coll["unite_subdir"] = os.path.dirname(rel)
                        stem = os.path.splitext(rel)[0] + (f"__{name}" if name else "")
                        rec.update(process(bpy, mod, coll, a, stem, t))
                        rec["total_s"] = round(time.perf_counter() - t0, 3)
                        fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
                        fh.flush()
                    bpy.ops.wm.read_homefile(use_empty=True)
                elif kind in ("fbx", "obj"):
                    coll = import_other(bpy, fp, kind)
                    t = time.perf_counter() - t0
                    coll["unite_source"] = fp
                    coll["unite_subdir"] = os.path.dirname(rel)
                    rec = dict(base)
                    rec.update(process(bpy, mod, coll, a, os.path.splitext(rel)[0], t))
                    rec["total_s"] = round(time.perf_counter() - t0, 3)
                    fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
                    fh.flush()
                    bpy.ops.wm.read_homefile(use_empty=True)
                else:
                    coll = mod.import_dae(bpy.context, fp)
                    t = time.perf_counter() - t0
                    coll["unite_subdir"] = os.path.dirname(rel)
                    rec = dict(base)
                    rec.update(process(bpy, mod, coll, a, os.path.splitext(rel)[0], t))
                    remove_collection(coll)
                    rec["total_s"] = round(time.perf_counter() - t0, 3)
                    fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
                    fh.flush()
            except Exception:
                rec = dict(base, status="error", error=traceback.format_exc()[-1500:],
                           total_s=round(time.perf_counter() - t0, 3))
                fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
                fh.flush()
                try:
                    bpy.ops.wm.read_homefile(use_empty=True)
                except Exception:
                    pass


def import_other(bpy, fp, kind):
    """Import .fbx / .obj with Blender's own importers into a new collection."""
    before = set(bpy.data.objects)
    if kind == "fbx":
        bpy.ops.import_scene.fbx(filepath=fp)
    else:
        bpy.ops.wm.obj_import(filepath=fp)
    new = [o for o in bpy.data.objects if o not in before]
    coll = bpy.data.collections.new(os.path.splitext(os.path.basename(fp))[0])
    bpy.context.scene.collection.children.link(coll)
    for o in new:
        for c in list(o.users_collection):
            c.objects.unlink(o)
        coll.objects.link(o)
    if not any(o.type == 'MESH' for o in new):
        raise RuntimeError("no mesh objects imported")
    return coll


def process(bpy, mod, coll, a, rel_stem, import_s):
    s = bpy.context.scene.unite_model
    src = [o for o in coll.all_objects if o.type == 'MESH']
    rec = {"import_s": round(import_s, 3), "objects_in": len(src),
           "tris_in": sum(sum(len(p.vertices) - 2 for p in o.data.polygons) for o in src)}
    t = time.perf_counter()
    obj, st = mod.repair_collection(bpy.context, coll, s)
    rec["repair_s"] = round(time.perf_counter() - t, 3)
    if obj is None:
        rec.update(status="error", error=f"repair failed: {st.get('error')}")
        return rec
    rec["verdict"] = obj.get("unite_verdict", "")
    rec["reason"] = obj.get("unite_verdict_reason", "")
    rec["tris_out"] = sum(len(p.vertices) - 2 for p in obj.data.polygons)
    for k in ("back_hits", "bottom_back_hits", "hole_rays", "overlapping_faces"):
        rec[k] = obj.get("unite_test_" + k, "")
    for k in ("flipped", "unrelated_parts", "overlap_faces_fixed", "open_undersides", "two_sided_faces",
              "holes_filled", "gaps_closed"):
        rec[k] = st.get(k, "")
    rec["test_s"] = st.get("test_seconds", "")
    rec["stats"] = {k: v for k, v in st.items() if isinstance(v, (int, float, str)) and k != "unrelated_summary"}
    if rec["verdict"] != "CORRECT":
        # where the problems are (for the report and for improving the plug-in)
        rec["missing"] = st.get("test_missing", [])
        polys = obj.data.polygons
        rec["back_faces"] = [{"center": [round(x, 3) for x in polys[i].center],
                              "normal": [round(x, 3) for x in polys[i].normal],
                              "area": round(polys[i].area, 4)}
                             for i in list(obj.get("unite_test_back_faces", []))[:15] if i < len(polys)]
    target = a.output if rec["verdict"] == "CORRECT" else a.to_check
    if target:
        path = os.path.join(target, out_rel(rel_stem) + ".glb")
        mod.export_glb(bpy.context, obj, path, s)
        rec["glb"] = path
    rec["status"] = "ok"
    return rec


if __name__ == "__main__":
    args = parse_args()
    if args.worker_list:
        worker(args)
    else:
        launch(args)
