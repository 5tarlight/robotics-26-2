# SO-101 asset

`so101_new_calib.urdf` is the follower-arm description from [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101), revision `141aea7bcac2744d92998e30268c413202a56f96`. It is included as the source of the controller’s calibrated joint origins and limits. The upstream Apache 2.0 license is in `LICENSE`.

`so101.usdc` is the corresponding fixed-base Isaac Sim 6.2 import, exported as a single USD with embedded visual and collision meshes. The joint position drive gains and force limits were adjusted for this scene. A higher-friction contact material was added to the two gripper jaws for rigid-body grasping.
