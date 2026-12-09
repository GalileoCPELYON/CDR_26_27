"""Robot épuré : URDF + maillages DAE de galileo_description -> un GLB, sans la pince.

Garde châssis, groupes moteur, odométrie, enveloppe, mât et LiDAR. Retire tout ce qui
prend les pierres (ascenseur à ventouses, tiroir, plaque, tête, pompes, AX-12, ToF).
Repère de sortie : base_link (REP-103, x avant, y gauche, z haut, axe des roues).
"""
import json, re, struct, sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

DESC = Path(sys.argv[1])
OUT = Path(sys.argv[2])
URDF = DESC / "urdf" / "galileo_cad.urdf.xacro"
DROP = re.compile(r"ascenseur_module_ventouse|suction_|pompes_pince|gripper_tof|^profile_2020_1$")


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin(el):
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, :3] = rpy_matrix(*map(float, o.get("rpy", "0 0 0").split()))
        T[:3, 3] = list(map(float, o.get("xyz", "0 0 0").split()))
    return T


root = ET.fromstring(URDF.read_text(encoding="utf-8"))
links = {l.get("name"): l for l in root.findall("link")}
children = {}
for j in root.findall("joint"):
    children.setdefault(j.find("parent").get("link"), []).append(j)

world = {"base_link": np.eye(4)}
group_of = {"base_link": "body"}
stack = ["base_link"]
wheel_axis = {}
while stack:
    p = stack.pop()
    for j in children.get(p, []):
        c = j.find("child").get("link")
        world[c] = world[p] @ origin(j)
        group_of[c] = group_of[p]
        stack.append(c)


def read_dae(path):
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    d = ET.parse(path).getroot()
    col = d.find(".//c:effect//c:diffuse/c:color", ns)
    rgb = tuple(round(float(v), 3) for v in col.text.split()[:3]) if col is not None else (0.6, 0.6, 0.6)
    arrays = {a.get("id"): np.array(a.text.split(), dtype=np.float32) for a in d.iterfind(".//c:float_array", ns)}
    v = n = None
    for a_id, arr in arrays.items():
        if "verts" in a_id:
            v = arr.reshape(-1, 3)
        elif "normal" in a_id:
            n = arr.reshape(-1, 3)
    tris = d.find(".//c:triangles", ns)
    stride = len(tris.findall("c:input", ns))
    idx = np.array(tris.find("c:p", ns).text.split(), dtype=np.int64).reshape(-1, stride)
    pos = v[idx[:, 0]]
    nor = n[idx[:, 1]] if (n is not None and stride > 1) else None
    return rgb, pos, nor


buckets = {}  # (group, rgb) -> list of (pos, nor)
kept, dropped = [], []
for name, link in links.items():
    vis = link.find("visual")
    if vis is None or name not in world:
        continue
    if DROP.search(name):
        dropped.append(name)
        continue
    mesh = vis.find("geometry/mesh")
    fn = mesh.get("filename").replace("${mesh_root}/", "")
    rgb, pos, nor = read_dae(DESC / "meshes" / fn)
    g = "enveloppe" if (name.startswith("enveloppe_4__") and not re.search(r"mat_|bau|anneau|puits|interrupteur|ecran|cadre", name)) else "body"
    T = world[name] @ origin(vis)
    R, t = T[:3, :3], T[:3, 3]
    p = pos @ R.T + t
    q = nor @ R.T if nor is not None else None
    buckets.setdefault((g, rgb), []).append((p.astype(np.float32), None if q is None else q.astype(np.float32)))
    kept.append(name)

# --- GLB -------------------------------------------------------------------------------
bin_parts, views, accessors, meshes, materials, nodes = [], [], [], [], [], []
mat_index = {}
offset = 0


def add_view(data, target):
    global offset
    pad = (-len(data)) % 4
    bin_parts.append(data + b"\0" * pad)
    views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(data), "target": target})
    offset += len(data) + pad
    return len(views) - 1


group_prims = {}
for (g, rgb), parts in buckets.items():
    p = np.concatenate([a for a, _ in parts])
    n = np.concatenate([b if b is not None else np.zeros_like(a) for a, b in parts])
    # dédoublonnage sommet+normale -> géométrie indexée
    key = np.round(np.hstack([p * 1e5, n * 1e3])).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    first = np.zeros(len(uniq), dtype=np.int64)
    first[inv[::-1]] = np.arange(len(inv))[::-1]
    up, un = p[first], n[first]
    un = un / np.maximum(np.linalg.norm(un, axis=1, keepdims=True), 1e-9)
    idx = inv.astype(np.uint32)
    vp = add_view(up.astype(np.float32).tobytes(), 34962)
    accessors.append({"bufferView": vp, "componentType": 5126, "count": len(up), "type": "VEC3",
                      "min": up.min(0).tolist(), "max": up.max(0).tolist()})
    a_p = len(accessors) - 1
    # normales int8 normalisées VEC3, pas de 4 octets (KHR_mesh_quantization)
    n4 = np.zeros((len(up), 4), dtype=np.int8)
    n4[:, :3] = np.clip(np.round(un * 127), -127, 127)
    vn = add_view(n4.tobytes(), 34962)
    views[vn]["byteStride"] = 4
    accessors.append({"bufferView": vn, "componentType": 5120, "normalized": True, "count": len(up), "type": "VEC3"})
    a_n = len(accessors) - 1
    if len(up) < 65536:
        vi = add_view(idx.astype(np.uint16).tobytes(), 34963); ct = 5123
    else:
        vi = add_view(idx.tobytes(), 34963); ct = 5125
    accessors.append({"bufferView": vi, "componentType": ct, "count": len(idx), "type": "SCALAR"})
    a_i = len(accessors) - 1
    if rgb not in mat_index:
        mat_index[rgb] = len(materials)
        materials.append({"name": "c%02x%02x%02x" % tuple(int(c * 255) for c in rgb),
                          "pbrMetallicRoughness": {"baseColorFactor": [*rgb, 1.0], "metallicFactor": 0.1,
                                                   "roughnessFactor": 0.7}, "doubleSided": True})
    group_prims.setdefault(g, []).append({"attributes": {"POSITION": a_p, "NORMAL": a_n}, "indices": a_i,
                                          "material": mat_index[rgb]})

for g, prims in group_prims.items():
    meshes.append({"name": g, "primitives": prims})
    node = {"name": g, "mesh": len(meshes) - 1}
    nodes.append(node)

binary = b"".join(bin_parts)
gltf = {"asset": {"version": "2.0", "generator": "galileo cad_to_glb"}, "scene": 0,
        "extensionsUsed": ["KHR_mesh_quantization"], "extensionsRequired": ["KHR_mesh_quantization"],
        "scenes": [{"nodes": list(range(len(nodes)))}], "nodes": nodes, "meshes": meshes,
        "materials": materials, "accessors": accessors, "bufferViews": views,
        "buffers": [{"byteLength": len(binary)}]}
js = json.dumps(gltf, separators=(",", ":")).encode()
js += b" " * ((-len(js)) % 4)
glb = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(binary))
glb += struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(binary), 0x004E4942) + binary
OUT.write_bytes(glb)

allp = np.concatenate([np.concatenate([a for a, _ in v]) for (g, _), v in buckets.items() if g == "body"])
print("kept", len(kept), "dropped", len(dropped), "size", len(glb))
print("body bbox min", allp.min(0).round(4), "max", allp.max(0).round(4))
print("groups:", list(group_prims))
print("dropped:", ", ".join(sorted(set(re.sub(r"_\d+$", "", d.split("__")[-1]) for d in dropped))))
