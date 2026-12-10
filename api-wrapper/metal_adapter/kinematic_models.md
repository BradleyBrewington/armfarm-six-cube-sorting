# Per-arm fitted geometric models

A frame may select a model through `kinematic_model` metadata with `id`,
relative `sdk_urdf` / `moveit_urdf` paths and their SHA256 checksums. Both
files must remain inside the frame directory. Frames without this metadata
retain the original installed models. This permits a corrected arm to use
an uncorrected peer model when the peer is excluded from the fit.

Equivalent joint offsets can be baked into joint origins as
`origin_new = origin_old * Rotation(local_joint_axis, offset)`. Encoder
feedback, hardware zeros and physical joint limits stay unchanged. For a
baked model, `joint_model_offsets_deg` must contain six zeros to prevent
double counting; gravity offsets must also be reviewed for the same reason.
The SDK receives the selected model for both kinematics and dynamics.

Use the same first-six kinematic transforms in SDK and collision models.
Preserve the collision model's local meshes, inertials and physical limits;
the SDK and MoveIt models can have different mass representations. Peer
geometry uses the peer frame's selected collision model.

The worker launcher loads the selected MoveIt URDF. Before enabling and on
scene verification, the motion guard checks the loaded `robot_description`
against that arm's selected model, ignoring XML layout and comments.
Missing models, checksum errors, double offsets and mismatched loaded
geometry fail closed.

A fitted base translation changes `wood_T_<arm>_base`. Preserve the old
physical datum as `physical_datum_wood_T_<arm>_base` so workspace limits and
board placement coordinates remain anchored to their measured reference.
Camera/table extrinsics do not change merely because an equivalent arm
geometry was fitted.

Model consistency tests do not establish physical accuracy. Before applying
a model, preserve rollback files and check actual supported fold poses,
departure/reverse corridors and complete proposed routes with the same
table, wrist camera, peer and object geometry. Preserve existing collision
exceptions and depth limits. Then independently validate the physical
positions and orientations. Keep unvalidated/excluded arms on their prior
models and keep commissioning agents paused.
