# Instructions for automated coding agents

This file applies to any automated tool that modifies this repository.

## Role

Agents handle implementation: repository setup, programming, building,
testing, running simulations, debugging and implementation-level
documentation. Research direction, architecture and research documentation are
produced separately. Specifications under `research/` and
`docs/architecture/` are authoritative requirements.

Agents must not:

- invent research findings, literature references or performance claims;
- write research or architecture documentation that has not been supplied;
- implement work from a later phase than the one currently under review;
- design new mechanical grippers, add RL, tactile intelligence or extra
  sensors outside the agreed scope;
- give controllers access to simulator-only information that would not exist
  on physical hardware;
- assume all grippers share the same commands or feedback.

## Git rules (mandatory)

- One meaningful engineering task per commit; no artificial commits.
- No AI co-author lines, no `Co-authored-by` trailers, and no AI tool named as
  author, co-author or contributor anywhere in the repository or its history.
- Preserve the existing Git author identity; never modify or spoof it.
- Concise, descriptive commit messages.
- Never commit untested implementation claims, secrets or credentials.

## Before committing

Run `scripts/check.sh` (and `scripts/check.sh --ros` when ROS 2 packages
changed) and report the actual results. Follow [CONTRIBUTING.md](CONTRIBUTING.md).

## Environment

- Ubuntu 24.04, ROS 2 Jazzy, Python 3.12 (the interpreter Jazzy is built
  against). Create the virtualenv with `--system-site-packages` so `rclpy`
  and friends are importable.
- ROS 2 packages live only in `ros2_ws/src/`.
