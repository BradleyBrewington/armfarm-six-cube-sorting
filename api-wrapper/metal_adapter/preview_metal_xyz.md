# Offline Metal kinematics helper

`preview_metal_xyz.cpp` is the source for the station's
`~/preview-metal-xyz.bin`; its shell wrapper sources the ROS environment.
It instantiates kinematics only, never a CAN manager. Endpoint IK success
does not approve a motion: the broker still checks joint limits, workspace
bounds, peer geometry and the full route before execution.

The final residual check uses the full KDL forward-kinematics frame.
Converting that frame to roll/pitch/yaw and back loses precision at pitch
plus or minus pi/2, including exactly downward gripper orientations. That
round trip could falsely reject a valid solution. The original strict
position and angular tolerances are retained.

Build against the same native SDK headers, TRAC-IK library, KDL and ROS
dependencies as the station SDK. Link to the controller's exact SDK library,
not a different global installation. Preserve the installed source, binary
and their hashes before replacement. With both station sessions inactive,
compile to a separate binary, run the offline regression tests and atomically
replace the executable. No broker restart or motor activation is needed.

On the configured SDK host, after sourcing its ROS setup:

```sh
METAL_PREVIEW_BINARY=/absolute/path/to/candidate \
METAL_PREVIEW_URDF=/absolute/path/to/metal_with_gripper.urdf \
python3 test_preview_metal_xyz.py
```

Also replay the station's saved candidate poses offline. Keep the capture
and result files outside Git. Compiler success and offline regression tests
are not physical commissioning acceptance.
