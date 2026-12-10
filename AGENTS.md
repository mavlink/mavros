# AGENTS.md

- Never print, echo, export, or otherwise output the value of any token/secret environment variable
  (e.g. `*_TOKEN`, `*_SECRET`, `*_KEY`, `*_PASSWORD`, `GH_TOKEN`, `GITHUB_*`). Reference them by name only.
- Keep changes minimal and scoped.
- Commit subject: `<component>: ...` (see `CONTRIBUTING.md`).
- Local builds and tests run in the podman container `ros2-<distro>`, which has the workspace root
  (the directory two levels above this one) mounted at `/ws`.
