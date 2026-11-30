"""Synthetic oracle cases for linear constraints (FieldZ fork, M2): a cantilever of ten beam2 loaded at the end of a
rigid arm, the arm made of three equations with rotation terms (rigid-arm-equations) or of a kinematic coupling whose
reference is the beam's tip node (rigid-arm-node-coupling). The arm's end is a node of no element.
Writes tests/oracle/<case>/{recipe,expected}.json and README.md. Usage: python3 -I rigid_arm.py <fork root>"""
import json, os, sys

L, N, A_ARM, P = 1000.0, 10, 200.0, 100.0
E, NU, B, H = 210000.0, 0.3, 20.0, 40.0

def closed_form():
    """Timoshenko cantilever under a tip force P (down) and the arm's moment M = a P (about +y):
    w = −(P L³/3EI + P L/(G A_s) + M L²/2EI), θ_y = P L²/2EI + M L/EI; the arm's end w − a θ_y."""
    i_y = B * H ** 3 / 12.0
    g = E / (2.0 * (1.0 + NU))
    a_s = 10.0 * (1.0 + NU) / (12.0 + 11.0 * NU) * B * H
    m = A_ARM * P
    w = -(P * L ** 3 / (3 * E * i_y) + P * L / (g * a_s) + m * L ** 2 / (2 * E * i_y))
    theta = P * L ** 2 / (2 * E * i_y) + m * L / (E * i_y)
    return w, theta, w - A_ARM * theta

def recipe(how):
    r = []
    for i in range(N + 1):
        r.append({"command": "mesh.node.add", "params": {"label": 1 + i, "xyz": [L * i / N, 0.0, 0.0]}})
    for i in range(N):
        r.append({"command": "mesh.element.add", "params": {"label": 1 + i, "kind": "beam2", "nodes": [1 + i, 2 + i]}})
    r.append({"command": "mesh.node.add", "params": {"label": 500, "xyz": [L + A_ARM, 0.0, 0.0]}})
    r += [
        {"command": "model.set.create", "params": {"name": "beam", "elements": list(range(1, N + 1))}},
        {"command": "model.set.create", "params": {"name": "root", "nodes": [1]}},
        {"command": "model.set.create", "params": {"name": "end", "nodes": [500]}},
        {"command": "model.material.create", "params": {"name": "Steel", "elastic": {"type": "isotropic", "young": E, "poisson": NU}}},
        {"command": "model.section.create", "params": {"name": "beam", "set": "beam", "material": "Steel",
            "kind": {"type": "beam", "profile": {"type": "rectangle", "width": B, "height": H}, "orientation": [0, 1, 0]}}},
    ]
    if how == "equations":
        # u_F = u_T + θ_T × r with r = (a, 0, 0): u_Fx = u_Tx, u_Fy = u_Ty + a θz, u_Fz = u_Tz − a θy.
        for k, terms in enumerate([
            [[500, 1, 1.0], [11, 1, -1.0]],
            [[500, 2, 1.0], [11, 2, -1.0], [11, 6, -A_ARM]],
            [[500, 3, 1.0], [11, 3, -1.0], [11, 5, A_ARM]],
        ]):
            r.append({"command": "model.equation.create", "params": {"name": f"arm-{'xyz'[k]}",
                "terms": [{"node": n, "dof": d, "coefficient": c} for n, d, c in terms]}})
    else:
        r.append({"command": "model.coupling.create", "params": {"name": "arm", "reference_node": 11, "set": "end", "kind": "kinematic"}})
    r += [
        {"command": "model.boundary_condition.create", "params": {"name": "clamp", "type": "fixed", "target": {"set": "root"}}},
        {"command": "model.load.create", "params": {"name": "push", "type": "force", "target": {"set": "end"}, "vector": [0, 0, -P]}},
        {"command": "model.step.create", "params": {"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": ["clamp"], "loads": ["push"]}},
        {"command": "solve.static", "params": {}, "id": "solve"},
    ]
    return r

def expected(how):
    w, theta, w_end = closed_form()
    exact = "the interdependent Timoshenko beam2 is exact for end loads at any number of elements, and the arm is an exact rigid link"
    probe = lambda node, ptr: {"command": "solve.probe", "params": {"step": "Load", "nodes": [node]}, "pointer": ptr}
    arm = "three linear equations with rotation terms" if how == "equations" else "a kinematic coupling to the tip node (its reference node)"
    return {
        "title": f"Cantilever loaded through a rigid arm made of {arm}",
        "kind": "theory",
        "source": "Timoshenko beam theory (S. P. Timoshenko, J. M. Gere, Mechanics of Materials, 1972, §9.9; shear coefficient G. R. Cowper, J. Appl. Mech. 33:335, 1966): a cantilever under a tip force P and moment M deflects w = P L³/(3EI) + P L/(κ G A) + M L²/(2EI) and turns θ = P L²/(2EI) + M L/(EI); a rigid arm of length a carries P to the tip as P and M = a P, and its end moves w + a θ",
        "quantities": [
            {"id": "w_tip", "quantity": "tip deflection u_z", "measure": probe(11, "/nodes/0/displacement/2"), "value": w,
             "tolerance": {"relative": 1e-9}, "reason": exact},
            {"id": "theta_tip", "quantity": "tip rotation θ_y", "measure": probe(11, "/nodes/0/rotation/1"), "value": theta,
             "tolerance": {"relative": 1e-9}, "reason": exact},
            {"id": "w_end", "quantity": "the arm's end u_z (a node of no element)", "measure": probe(500, "/nodes/0/displacement/2"), "value": w_end,
             "tolerance": {"relative": 1e-9}, "reason": exact},
            {"id": "reaction", "quantity": "total reaction z", "measure": {"from": "solve", "pointer": "/reaction_total/2"}, "value": P,
             "tolerance": {"relative": 1e-9}, "reason": "equilibrium holds to rounding"},
            {"id": "reaction_moment", "quantity": "reaction moment about the origin, y (the root's reaction moment)",
             "measure": {"command": "results.reactions", "params": {"step": "Load"}, "pointer": "/total/moment/1"}, "value": -(L + A_ARM) * P,
             "tolerance": {"relative": 1e-9}, "reason": "equilibrium about the origin: the clamp's reaction moment balances P at x = L + a"},
        ],
    }

README = """# {name}

A steel cantilever, 1000 long, rectangle 20 × 40, ten two-node Timoshenko beams, clamped at the origin. A rigid arm of
length 200 continues the beam's axis from the tip (node 11) to node 500, which belongs to no element; a force of 100
pushes node 500 down. The arm is {arm}.

The arm carries the load to the tip as the force and the moment 200 × 100 about y. The tip deflection and rotation are
the Timoshenko cantilever's under that force and moment; node 500 follows the tip rigidly, u_z(500) = u_z(11) − 200 θ_y.
Equilibrium about the origin needs the clamp's reaction moment, which `results.reactions` adds to the moment of the
reaction forces.
"""

def main(root):
    for case, how, arm in [("rigid-arm-equations", "equations", "three equations: u_x(500) = u_x(11), u_y(500) = u_y(11) + 200 θ_z(11), u_z(500) = u_z(11) − 200 θ_y(11); each term is a length, so the rotations' coefficients are lengths"),
                           ("rigid-arm-node-coupling", "coupling", "a kinematic coupling of node 500 to the tip node as its reference node (`reference_node`), all six degrees of freedom")]:
        d = os.path.join(root, "tests", "oracle", case)
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "recipe.json"), "w") as f:
            f.write("[\n" + ",\n".join(" " + json.dumps(c) for c in recipe(how)) + "\n]\n")
        with open(os.path.join(d, "expected.json"), "w") as f:
            json.dump(expected(how), f, indent=1)
            f.write("\n")
        with open(os.path.join(d, "README.md"), "w") as f:
            f.write(README.format(name=case, arm=arm))

if __name__ == "__main__":
    main(sys.argv[1])
