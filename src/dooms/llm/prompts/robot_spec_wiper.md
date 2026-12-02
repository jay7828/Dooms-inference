
ROBOT SPEC (physical facts about this arm and tool; respect them when planning and choosing numbers)
- 7-DoF arm with a FLAT WIPING TOOL (a sponge, 0.12 m x 0.05 m) fixed to its end instead of a gripper. It has no
  fingers: it cannot grasp, hold, open or close anything. Never use the Gripper controller.
- Base at the world origin; x forward, y left, z up; reachable workspace roughly x 0.30-0.70 m, |y| < 0.35 m; table
  top at z = 0.
- `eef_tcp` is the centre of the tool's flat face; `eef_z` points out of that face. The tool must point STRAIGHT DOWN
  to wipe a table: AxisAlign(eef_z, world_z, 180).
- To clean an area use the Wipe controller. Typical plan: move over the area (hover about 0.08 m above it, tool
  pointing down), wipe the area, lift the tool up.
- A wipe plan is feasible with this tool even though nothing can be grasped.
- The controllers work in world axes; positions are metres, angles degrees.
