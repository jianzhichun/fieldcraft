"""Synthetic oracle cases for layered shells (FieldZ fork, M1): simply supported strips under a central line load,
one quad4 across the width, Poisson ratios 0 so each strip is a beam. Writes tests/oracle/<case>/{recipe,expected}.json.
Usage: python3 -I composite_strips.py <fork root>"""
import json, math, os, sys

def strip(n, length, width, x0=0.0, y0=0.0, first=1):
    nodes, elems = [], []
    for i in range(n + 1):
        x = x0 + length * i / n
        nodes.append({"command": "mesh.node.add", "params": {"label": first + 2 * i, "xyz": [x, y0, 0.0]}})
        nodes.append({"command": "mesh.node.add", "params": {"label": first + 2 * i + 1, "xyz": [x, y0 + width, 0.0]}})
    for i in range(n):
        a, b = first + 2 * i, first + 2 * i + 1
        elems.append({"command": "mesh.element.add", "params": {"label": first + i, "kind": "quad4", "nodes": [a, a + 2, a + 3, b]}})
    return nodes, elems

def beam_case(name, plies, materials, length, width, load, n, title, source, reason, value, tolerance, extra=None):
    """One strip (or several, `extra`) simply supported at x = 0 (pinned) and x = L (roller), a total `load` down at mid-span."""
    strips = [dict(plies=plies, orientation=None, y0=0.0, first=1, tag="")] + (extra or [])
    recipe, quantities = [], []
    for s in strips:
        nodes, elems = strip(n, length, width, 0.0, s["y0"], s["first"])
        recipe += nodes + elems
    for m in materials:
        recipe.append({"command": "model.material.create", "params": m})
    bcs, loads = [], []
    for s in strips:
        f, t = s["first"], s["tag"]
        mid = f + n  # node pair at i = n/2: labels f + 2 (n/2) and + 1
        recipe += [
            {"command": "model.set.create", "params": {"name": f"plate{t}", "elements": list(range(f, f + n))}},
            {"command": "model.set.create", "params": {"name": f"left{t}", "nodes": [f, f + 1]}},
            {"command": "model.set.create", "params": {"name": f"right{t}", "nodes": [f + 2 * n, f + 2 * n + 1]}},
            {"command": "model.set.create", "params": {"name": f"corner{t}", "nodes": [f]}},
            {"command": "model.set.create", "params": {"name": f"mid{t}", "nodes": [mid, mid + 1]}},
        ]
        kind = {"type": "composite", "plies": s["plies"]}
        if s["orientation"]:
            kind["orientation"] = s["orientation"]
        recipe.append({"command": "model.section.create", "params": {"name": f"plate{t}", "set": f"plate{t}", "kind": kind}})
        recipe += [
            {"command": "model.boundary_condition.create", "params": {"name": f"pin{t}", "type": "displacement", "target": {"set": f"left{t}"}, "values": [0, None, 0, None, None, None]}},
            {"command": "model.boundary_condition.create", "params": {"name": f"roll{t}", "type": "displacement", "target": {"set": f"right{t}"}, "values": [None, None, 0, None, None, None]}},
            {"command": "model.boundary_condition.create", "params": {"name": f"side{t}", "type": "displacement", "target": {"set": f"corner{t}"}, "values": [None, 0, None, None, None, None]}},
            {"command": "model.load.create", "params": {"name": f"push{t}", "type": "force", "target": {"set": f"mid{t}"}, "vector": [0, 0, -load]}},
        ]
        bcs += [f"pin{t}", f"roll{t}", f"side{t}"]
        loads.append(f"push{t}")
        quantities.append({
            "id": f"w_mid{t}",
            "quantity": f"mid-span deflection u_z{(' of the strip ' + t.strip('_')) if t else ''}",
            "measure": {"command": "solve.probe", "params": {"step": "Load", "nodes": [mid]}, "pointer": "/nodes/0/displacement/2"},
            "value": -value, "tolerance": {"relative": tolerance}, "reason": reason,
        })
    recipe.append({"command": "model.step.create", "params": {"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": bcs, "loads": loads}})
    recipe.append({"command": "solve.static", "params": {}, "id": "solve"})
    quantities.append({"id": "reaction", "quantity": "total reaction z", "measure": {"from": "solve", "pointer": "/reaction_total/2"},
                       "value": load * len(strips), "tolerance": {"relative": 1e-9}, "reason": "equilibrium holds to rounding"})
    return recipe, {"title": title, "kind": "theory", "source": source, "quantities": quantities}

def whitney(z, q, g):
    """Transverse shear stiffness per width of a stack (Whitney 1973): (∫ τ²/G)⁻¹ for a unit shear force."""
    first = sum(qk * (z[k + 1] - z[k]) for k, qk in enumerate(q))
    zn = sum(qk * (z[k + 1] ** 2 - z[k] ** 2) / 2 for k, qk in enumerate(q)) / first
    d = sum(qk * ((z[k + 1] - zn) ** 3 - (z[k] - zn) ** 3) / 3 for k, qk in enumerate(q))
    start, comp = 0.0, 0.0
    for k, qk in enumerate(q):
        z1, z2 = z[k], z[k + 1]
        tau = lambda s: start - qk * ((s - zn) ** 2 - (z1 - zn) ** 2) / (2 * d)
        m, h = (z1 + z2) / 2, (z2 - z1) / 2
        comp += sum(w * h * tau(m + x * h) ** 2 / g[k] for x, w in ((-math.sqrt(.6), 5 / 9), (0, 8 / 9), (math.sqrt(.6), 5 / 9)))
        start = tau(z2)
    return 1 / comp

def main(root):
    face = {"name": "Face", "elastic": {"type": "isotropic", "young": 70000.0, "poisson": 0.0}}
    core = {"name": "Core", "elastic": {"type": "engineering_constants", "young": [1.0, 1.0, 1.0], "poisson": [0.0, 0.0, 0.0], "shear": [0.4, 30.0, 30.0]}}
    tf, c, b, ef, gc = 0.5, 20.0, 20.0, 70000.0, 30.0
    d = c + tf
    ei = b * (2 * ef * (tf ** 3 / 12 + tf * (d / 2) ** 2) + 1.0 * c ** 3 / 12)
    s = gc * b * d * d / c
    plies = [{"material": "Face", "thickness": tf}, {"material": "Core", "thickness": c}, {"material": "Face", "thickness": tf}]
    src = ("H. G. Allen, Analysis and Design of Structural Sandwich Panels, Pergamon 1969, ch. 2: a simply supported sandwich "
           "beam under a central load deflects w = P L³/(48 D) + P L/(4 S), D the faces' and core's bending stiffness, "
           "S = G_c b d²/c with d the distance between the faces' centroids")
    for case, length, load, share in [("composite-sandwich-strip-shear", 200.0, 100.0, "shear about 78 %"),
                                      ("composite-sandwich-strip-bending", 2000.0, 1.0, "shear about 3 %")]:
        w = load * length ** 3 / (48 * ei) + load * length / (4 * s)
        recipe, expected = beam_case(case, plies, [face, core], length, b, load, 100,
            f"Sandwich strip, simply supported, central line load ({share} of the deflection)", src,
            "Allen's thin-face sandwich theory against layered MITC4 shells (100 elements); the shell keeps the faces' own "
            "shear and the core's bending, which Allen's S leaves out, by less than 0.05 %", w, 0.005)
        write(root, case, recipe, expected)
    # Cross-ply [0/90/90/0] strip, and the same stack placed by the material axis (Y, plies turned by -90°): equal.
    e1, e2, g12, g13, g23, t = 140000.0, 10000.0, 5000.0, 5000.0, 3600.0, 0.25
    ortho = {"name": "Carbon", "elastic": {"type": "engineering_constants", "young": [e1, e2, e2], "poisson": [0.0, 0.0, 0.0], "shear": [g12, g13, g23]}}
    z = [-0.5, -0.25, 0.0, 0.25, 0.5]
    q = [e1, e2, e2, e1]
    gx = [g13, g23, g23, g13]
    b2, length = 5.0, 100.0
    ei = b2 * sum(qk * (z[k + 1] ** 3 - z[k] ** 3) / 3 for k, qk in enumerate(q))
    h = b2 * whitney(z, q, gx)
    w = length ** 3 / (48 * ei) + length / (4 * h)
    cross = [{"material": "Carbon", "thickness": t, "angle": a} for a in (0, 90, 90, 0)]
    turned = [{"material": "Carbon", "thickness": t, "angle": a} for a in (-90, 0, 0, -90)]
    recipe, expected = beam_case("composite-crossply-strip", cross, [ortho], length, b2, 1.0, 100,
        "Cross-ply [0/90/90/0] strip, simply supported, central line load; the same stack by its material axis",
        "classical lamination theory (Jones, Mechanics of Composite Materials, 2nd ed. 1999, §4.2) with ν = 0, so the strip "
        "bends as a beam of stiffness b Σ E_k ∫ z²; transverse shear by Whitney's equilibrium correction (J. Appl. Mech. "
        "40:302, 1973), 0.3 % of the deflection",
        "laminate beam theory against layered MITC4 shells (100 elements); the second strip turns the material axis to Y "
        "and every ply by -90°, the same laminate", w, 0.005,
        extra=[dict(plies=turned, orientation={"axis": [0.0, 1.0, 0.0]}, y0=20.0, first=1001, tag="_turned")])
    write(root, "composite-crossply-strip", recipe, expected)

def write(root, case, recipe, expected):
    d = os.path.join(root, "tests", "oracle", case)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "recipe.json"), "w") as f:
        f.write("[\n" + ",\n".join(" " + json.dumps(c) for c in recipe) + "\n]\n")
    with open(os.path.join(d, "expected.json"), "w") as f:
        json.dump(expected, f, indent=1, ensure_ascii=False)
        f.write("\n")
    print(case, [round(q["value"], 9) for q in expected["quantities"]])

main(sys.argv[1])
