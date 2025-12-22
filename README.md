# Self-Locomoted Articulated Tree

- There is always exactly one planted joint.
- Any joint can be the planted joint.
- Planted joint cannot move.
- Attempting to move the planted joint will instead move the entire body.

Move algorithm:
- Forward pass on the core chain.
- Backward pass on the core chain.
- Restore loose branches.
- If end effector is the planted joint, move entire body.

Also need some sort of weight on the links or joints.
