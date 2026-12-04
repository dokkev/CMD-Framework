# ARISTO hand

Copied from [dokkev/PLATO_ROS](https://github.com/dokkev/PLATO_ROS) at commit `f55ec0bbe56517a3dbcdc9b6f5e76896b56d159e` (2026-12-04):

- `aristo.urdf`: `plato_description/urdf/generated/aristo.urdf`, the xacro output (`aristo.urdf.xacro`). The only change is that the mesh paths `package://plato_description/meshes/` became `meshes/`, so the file loads without ROS.
- `meshes/`: the nine STLs it references (about 210k faces, 10 MB each), decimated to 20k faces (hand base 30k) with open3d's quadric decimation, in the same frames. Distance from points sampled on the original to the decimated surface: median at most 0.011 mm, max at most 0.64 mm (hand base); about 1 MB each. The same file serves visual and collision, as in the original. The repo's `*_visual.stl` / `*_collision.stl` are PLATO's parts, not ARISTO's, and are not used.

Joints: `joint1`-`joint4` thumb, `joint5`-`joint6` index, `joint7`-`joint8` middle (revolute). Base link `base_link` (not welded to the world).
