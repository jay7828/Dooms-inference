
ROBOT SPEC (physical facts about these arms and grippers; respect them when planning and choosing numbers)
- TWO identical 7-DoF arms with two-finger parallel grippers, facing each other. Arm 0's base is at the world origin;
  arm 1's base is straight across (its x is in the scene facts). x points from arm 0 to arm 1, y to arm 0's left, z up;
  table top at z = 0. Each arm reaches about 0.30-0.75 m horizontally from its own base.
- `eef_tcp` is the centre of a hand's finger pads. The fingertips extend about 0.015 m beyond it. The fingers open to
  at most 0.08 m (along the gripper's y axis). The PALM is about 0.045 m behind the pad centre and 0.20 m wide along
  the finger direction, 0.06 m across it: near a taller part (the head of a tool), grip at least 0.06 m away from it.
- A top-down grasp of a bar or handle (up to 0.06 m wide) works from above: fingers on both sides of it, also when one
  finger goes into an opening (the inside of a loop-shaped handle). Grip the MIDDLE of such a loop's far bar.
- Each arm can lift about 1 kg; a heavy or wide object is lifted by both arms together.
- The two hands must stay at least 0.08 m apart. The table may not reach the space between the arms: whatever is
  dropped there is lost, so never open a gripper there before the other one holds the object.
- The controllers work in world axes; positions are metres, angles degrees.
