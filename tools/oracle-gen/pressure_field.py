"""Synthetic oracle case for pressure fields (FieldZ fork, M3): a cantilever strip of quad4 shells (Poisson ratio 0, so a
beam) under a pressure field falling linearly from the root to zero at the tip, one value per element.
Writes tests/oracle/pressure-field-cantilever/{recipe,expected}.json and README.md. Usage: python3 -I pressure_field.py <fork root>"""
import json, os, sys

L, B, T, N, E, P0 = 100.0, 10.0, 1.0, 40, 200000.0, 0.01

def main(root):
    r = []
    for i in range(N + 1):
        x = L * i / N
        r.append({"command": "mesh.node.add", "params": {"label": 1 + 2 * i, "xyz": [x, 0.0, 0.0]}})
        r.append({"command": "mesh.node.add", "params": {"label": 2 + 2 * i, "xyz": [x, B, 0.0]}})
    faces = []
    for i in range(N):
        a = 1 + 2 * i
        r.append({"command": "mesh.element.add", "params": {"label": 1 + i, "kind": "quad4", "nodes": [a, a + 2, a + 3, a + 1]}})
        # The element's own value: the linear law at its middle, pressing on the positive side (face 1, pushing −z).
        faces.append([1 + i, 1, P0 * (1.0 - (i + 0.5) / N)])
    r += [
        {"command": "model.set.create", "params": {"name": "strip", "elements": list(range(1, N + 1))}},
        {"command": "model.set.create", "params": {"name": "root", "nodes": [1, 2]}},
        {"command": "model.set.create", "params": {"name": "tip", "nodes": [1 + 2 * N, 2 + 2 * N]}},
        {"command": "model.material.create", "params": {"name": "Steel", "elastic": {"type": "isotropic", "young": E, "poisson": 0.0}}},
        {"command": "model.section.create", "params": {"name": "strip", "set": "strip", "material": "Steel", "kind": {"type": "shell", "thickness": T}}},
        {"command": "model.boundary_condition.create", "params": {"name": "clamp", "type": "fixed", "target": {"set": "root"}}},
        {"command": "model.load.create", "params": {"name": "wind", "type": "pressure_field", "faces": faces}},
        {"command": "model.step.create", "params": {"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": ["clamp"], "loads": ["wind"]}},
        {"command": "solve.static", "params": {}, "id": "solve"},
    ]
    i_area = B * T ** 3 / 12.0
    q0 = P0 * B
    w = -q0 * L ** 4 / (30.0 * E * i_area)
    total = sum(f[2] for f in faces) * (L / N) * B
    expected = {
        "title": "Cantilever strip under a pressure field falling linearly to zero at the tip, one value per element",
        "kind": "theory",
        "source": "Euler–Bernoulli cantilever under a distributed load q(x) = q0 (1 − x/L): tip deflection q0 L⁴/(30 E I) (W. C. Young, R. G. Budynas, Roark's Formulas for Stress and Strain, 7th ed., Table 8.1 case 2a)",
        "quantities": [
            {"id": "w_tip", "quantity": "tip deflection u_z", "measure": {"command": "solve.probe", "params": {"step": "Load", "nodes": [1 + 2 * N]}, "pointer": "/nodes/0/displacement/2"},
             "value": w, "tolerance": {"relative": 0.005},
             "reason": "40 MITC4 shells with ν = 0 and L/t = 100 bend as the thin beam; each element's constant pressure is the linear law at its middle, which keeps the load's resultant and moves its moment by O(1/N²)"},
            {"id": "reaction", "quantity": "total reaction z", "measure": {"from": "solve", "pointer": "/reaction_total/2"}, "value": total,
             "tolerance": {"relative": 1e-9}, "reason": "the reactions balance Σ p A of the field to rounding"},
            {"id": "applied", "quantity": "load resultant z before solving", "measure": {"command": "model.step.resultant", "params": {"step": "Load"}, "pointer": "/force/2"},
             "value": -total, "tolerance": {"relative": 1e-9}, "reason": "the field's consistent nodal forces sum to −Σ p A n"},
        ],
    }
    d = os.path.join(root, "tests", "oracle", "pressure-field-cantilever")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "recipe.json"), "w") as f:
        f.write("[\n" + ",\n".join(" " + json.dumps(c) for c in r) + "\n]\n")
    with open(os.path.join(d, "expected.json"), "w") as f:
        json.dump(expected, f, indent=1)
        f.write("\n")
    with open(os.path.join(d, "README.md"), "w") as f:
        f.write("# pressure-field-cantilever\n\nA steel strip 100 long, 10 wide and 1 thick, forty quad4 shells with Poisson's ratio 0, clamped at x = 0. A\n"
                "pressure field gives each element its own pressure, the law p0 (1 − x/L) at the element's middle (p0 = 0.01),\n"
                "pressing on the shells' positive side. The strip bends as a cantilever under q(x) = p0 b (1 − x/L): the tip\n"
                "deflects q0 L⁴/(30 E I). The reactions, and the step's load resultant before solving, are −Σ p A.\n")

if __name__ == "__main__":
    main(sys.argv[1])
