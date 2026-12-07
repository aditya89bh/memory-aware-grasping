# Provenance: Franka Emika Panda hand (MuJoCo Menagerie)

| | |
|---|---|
| Upstream | https://github.com/google-deepmind/mujoco_menagerie |
| Directory | `franka_emika_panda/` |
| Revision | `526cc497b73413ecd990200b926be9357c6e6b26` (2026-12-03) |
| Licence | Apache-2.0 (`LICENSE`, unmodified); no `NOTICE` file upstream |
| Required MuJoCo | >= 2.3.3 (this project: 3.12.0) |

Vendored files, byte-identical to the upstream revision:

- `hand.xml` (hand-only model: `hand`, `left_finger`, `right_finger`,
  `finger_joint1`, `finger_joint2`, tendon `split`, actuator `actuator8`)
- `assets/hand.stl`, `assets/hand_0.obj` … `assets/hand_4.obj`,
  `assets/finger_0.obj`, `assets/finger_1.obj` (the meshes `hand.xml` uses)
- `LICENSE`, `README.md`, `CHANGELOG.md`

Not vendored: the arm (`panda.xml` and its meshes), MJX variants, scenes and
`panda.png` (referenced by the upstream README).

Files in this directory must not be edited. Adaptations for this project live
outside `third_party/` and reference these files.
`test/test_third_party_models.py` checks the SHA-256 checksums below.

```text
d2a6539d0fd7c55c75c14f11c78f04505ee33f31d93e6112e3ad7120e5ee786a  hand.xml
a6cba85bc92e0cff7a450b1d873c0eaa2e9fc96bf472df0247a26bec77bf3ff9  LICENSE
e12684556d0154bdf2a9e77e7009ed680cd06ca89904f9e6303050f9fe59300c  README.md
282ad32b9d0db6b9f355bf03a339cc73d38cdafe43120adfb3bf2aed47d393d8  CHANGELOG.md
215098c0fcdf7192f6c503a37cf49e3efecf8a9e1320f02b17c5584d89cc5b2c  assets/finger_0.obj
cf239e9aca26bba09dbbf1c544c47d87cfc9a2f0637c8bb786af750b6d4eca44  assets/finger_1.obj
94493e94f30fe940f2c8ca2f155c3bbe67bbff406d3edf5e261670d2f0f6e2ed  assets/hand.stl
b94aab901086f85df04c019b30f43bf9aa23a7ad0443ec80a8c14662a41cabd2  assets/hand_0.obj
cd76f7494bb314406a1819c46eb826ee254894f87235714f604a470653d9badb  assets/hand_1.obj
e0f44a71712afa5b98eb20355eff17763d3e2e19f459b2bef19abed3727e64b3  assets/hand_2.obj
a431a06d99e88a1b322b3122a01424ee7704daeaad0bc343b90b9604f014ad0c  assets/hand_3.obj
21f96ef6a8de082e41b1ea9834f1043de359e5d60305541bcb63539581f53bff  assets/hand_4.obj
```
