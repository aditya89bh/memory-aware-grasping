# Provenance: Robotiq 2F-85 (MuJoCo Menagerie)

| | |
|---|---|
| Upstream | https://github.com/google-deepmind/mujoco_menagerie |
| Directory | `robotiq_2f85/` |
| Revision | `526cc497b73413ecd990200b926be9357c6e6b26` (2026-12-03) |
| Licence | BSD-2-Clause, Copyright (c) 2013, ROS-Industrial (`LICENSE`, unmodified) |
| Required MuJoCo | >= 2.2.2 (this project: 3.12.0) |

Vendored files, byte-identical to the upstream revision:

- `2f85.xml` (gripper model: driver, coupler, spring-link and follower
  joints per side, tendon `split`, actuator `fingers_actuator`)
- `assets/*.stl` (all eight meshes `2f85.xml` uses; `base.stl` 1.7 MB and
  `base_mount.stl` 1.1 MB are the largest files in the repository)
- `LICENSE`, `README.md`, `CHANGELOG.md`

Not vendored: `scene.xml` and `2f85.png` (referenced by the upstream README).

Files in this directory must not be edited. Adaptations for this project live
outside `third_party/` and reference these files.
`test/test_third_party_models.py` checks the SHA-256 checksums below.

```text
d48aca5f9151798ffd38111ce4e8b2081f3ec2d4f525161b33643451580010de  2f85.xml
3d5edd18d1e22a17666e9bb84270171ed5ac90b192d24e0177fd171708ea2316  LICENSE
a10f34027d417f8f7b9102b74b42976031f0246f3090444728ab322bc4632aaf  README.md
38082db6de93a95ef85a319c2a8cac8b1dbcff597a718d8cdf843c339e7b23a6  CHANGELOG.md
1c7b9f2bd92d705fc4e897c94e905973a3c05f406845e942229433deb7041453  assets/base.stl
87971dfdd6e5311b5a723e7b73c4701ebf5c2364df671500f30dfc1c53c8e61a  assets/base_mount.stl
d5ee95e62f8415bf5b6e503c831a958f5fc1990bf9b2865329ec38a28932727c  assets/coupler.stl
bbd6e868b1778bead60d2516c7ede581d7ad4e431744b1828757d6ea5129c112  assets/driver.stl
633793332c081641ce200df27a40643cc293b29956e3cb5cb29cb811c33ef1c7  assets/follower.stl
4af1fa8d9bb285abecbf5dfc88e74cb30f059a7a074c2030dc35e9ee4316019d  assets/pad.stl
ca20c0fa61e6d3ce7b04bed25360e048e31dfd88ace04187aa6d9e8f4ca3fd0f  assets/silicone_pad.stl
4fb74a8a0d76c0e471cf19fd48bc676fd5b19123798e7a39eb6aa56869354283  assets/spring_link.stl
```
