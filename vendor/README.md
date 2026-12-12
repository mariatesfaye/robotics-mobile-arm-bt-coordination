Official Universal Robots packages, Humble branch:

```bash
vcs import vendor < robotics.repos
```

`ur_description` / `ur_moveit_config` are also installed from apt in the Docker image when available. The simulation SDF uses the published UR5e DH table so the cell still runs if vendor meshes are missing.
