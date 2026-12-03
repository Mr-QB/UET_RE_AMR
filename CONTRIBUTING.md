# Contributing to UET_RE_AMR

Guidelines for branching, commits, pull requests, and code style in `UET_RE_AMR`.

## Branching Strategy

Keep `main` in a working, deployable state. All changes go through Pull Requests into `main`.

```text
main        <-- Stable baseline (PRs only)
feat/*      <-- New features, refactors, or experiments
fix/*       <-- Bug fixes
chore/*     <-- Tooling, CI, docs, or repository maintenance
```

### Branch Naming Rules

- Use lowercase kebab-case (`a-z`, `0-9`, `-`, `/`).
- No spaces, underscores, or uppercase letters.
- Format: `<type>/<scope>-<short-description>` (or `<type>/<short-description>`).
- Keep descriptions concise (2–4 words).

### Branch Examples

```text
feat/nav-global-planner
feat/fw-motor-pid-tuning
feat/perception-people-mask
fix/odom-drift
fix/uart-bridge-timeout
chore/github-pr-template
```

## Workflow & Commits

- Branch off an up-to-date `main`.
- Run `git lfs install` when working with large assets.
- Follow [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/):

```text
<type>(<scope>): <subject>
```

Types: `feat` | `fix` | `docs` | `refactor` | `perf` | `test` | `build` | `chore`

Scopes: `nav` | `hw` | `fw` | `perception` | `maps` | `localization` | `control` | `teleop` | `msgs` | `bringup` | `desc` | `docker` | `scripts` | `docs`

For tuning changes, use:

```text
tune(<scope>): <what changed and why
```

Keep one concern per commit.

## Pull Request Rules

- Keep PRs small, focused, and easy to review.
- Target `main` unless otherwise agreed.
- Use the repository Pull Request template.
- Include a clear summary and link related issues (e.g. `Closes #123`).
- CI checks and applicable linters must pass before merging.
- Require at least one approval from a relevant owner or teammate.
- No direct pushes to `main`.
- Include brief test evidence (commands, simulation/RViz, bags/logs, or hardware bench checks).
- Update documentation, launch files, or configuration notes when behavior changes.

## Code Style

Follow the [ROS 2 Jazzy coding guidelines](https://docs.ros.org/en/jazzy/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html) and repository configurations:

- C/C++: `.clang-format`
- Python: `.flake8`

Avoid unrelated formatting changes.

## Large Files

- Use Git LFS for large binary assets that need version control.
- Commit `.gitattributes` after adding new LFS tracking rules.
- Do not commit generated build artifacts, temporary datasets, or downloaded model weights unless explicitly required.
