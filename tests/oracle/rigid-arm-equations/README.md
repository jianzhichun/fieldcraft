# rigid-arm-equations

A steel cantilever, 1000 long, rectangle 20 × 40, ten two-node Timoshenko beams, clamped at the origin. A rigid arm of
length 200 continues the beam's axis from the tip (node 11) to node 500, which belongs to no element; a force of 100
pushes node 500 down. The arm is three equations: u_x(500) = u_x(11), u_y(500) = u_y(11) + 200 θ_z(11), u_z(500) = u_z(11) − 200 θ_y(11); each term is a length, so the rotations' coefficients are lengths.

The arm carries the load to the tip as the force and the moment 200 × 100 about y. The tip deflection and rotation are
the Timoshenko cantilever's under that force and moment; node 500 follows the tip rigidly, u_z(500) = u_z(11) − 200 θ_y.
Equilibrium about the origin needs the clamp's reaction moment, which `results.reactions` adds to the moment of the
reaction forces.
