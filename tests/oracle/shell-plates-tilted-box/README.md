# Shell mesh of a tilted open box of plates with holes: exact area, shared nodes, valid elements

An open box 100 × 60 × 40 made of five plates given as 3D outlines (`mesh.shell.faces`), with a
regular hexagonal hole (circumradius 10) in one wall and a 30 × 15 rectangular hole in the floor,
turned by 0.7 rad about the axis (1, 2, 3) and shifted by (5, −3, 11), so no plate lies in a
coordinate plane. Element size 8; quadrilaterals.

Every plate is bounded by straight edges, so the elements tile the plates exactly and their total
area is the plates' area, 100·60 + 2·100·40 + 2·60·40 − (3√3/2)·10² − 30·15, to round-off. The
floor and the walls share the curves along their joints, each divided once, so no two nodes
coincide and no element edge lies on another without sharing its nodes. Every element is valid.

`recipe.json` is written by a script from the untilted outlines (the rotation by Rodrigues'
formula); the numbers are its output.
