<!-- omit in toc -->
# Contributing to gim_arm_control

Thanks for contributing to `gim_arm_control`.

This project is a C++/Python hybrid library for CAN-based control of 6-DOF robot arms. Typical contributions include:
- Low-level C++ hardware interfaces (CAN, device drivers, limits, and safety logic)
- Python bindings and high-level controllers
- Build tooling (CMake) and scripts (`sh/`)
- Examples, documentation, and configuration

<!-- omit in toc -->
## Table of Contents

- [Contribution Workflow](#contribution-workflow)
- [Local Development and Validation](#local-development-and-validation)
  - [1) Install and Enable pre-commit](#1-install-and-enable-pre-commit)
  - [2) Recommended Validation for C++ Changes](#2-recommended-validation-for-c-changes)
  - [3) Recommended Validation for Python Changes](#3-recommended-validation-for-python-changes)
- [Code Style and Quality Requirements](#code-style-and-quality-requirements)
- [Pre-commit Checks](#pre-commit-checks)
- [Commit Message Requirements](#commit-message-requirements)
- [PR Requirements](#pr-requirements)

## Contribution Workflow

All changes are merged through GitHub Pull Requests.

1. Fork and clone the repository:
   - https://github.com/Iron-Wph/gim_arm_control/fork
2. Create a branch from `main`:

```bash
git checkout main
git pull origin main
git checkout -b feature/your-feature-name
```

3. Complete local validation, then push your branch:

```bash
git push origin feature/your-feature-name
```

4. Open a PR:
   - https://github.com/Iron-Wph/gim_arm_control/compare

## Local Development and Validation

### 1) Install and Enable pre-commit

```bash
pip install pre-commit
pre-commit install --hook-type pre-commit --hook-type commit-msg
pre-commit run --all-files
```

### 2) Recommended Validation for C++ Changes

```bash
mkdir -p build
cd build
cmake ..
make -j$(nproc)
```

### 3) Recommended Validation for Python Changes

```bash
cd python
pip install -e .
```

> Note: some examples require real CAN hardware. If hardware is not available locally, at least complete static checks and build validation, and clearly describe test limitations in your PR.

## Code Style and Quality Requirements

- **Consistency first**: follow the existing style in the file/module you are editing; avoid unrelated refactoring.
- **Keep changes minimal**: only modify what is needed for the current task; avoid unrelated formatting noise.
- **Safety and robustness**:
  - Handle boundary conditions, invalid inputs, and device fault states explicitly.
  - Error messages should be actionable and easy to trace; avoid vague or empty messages.
- **Sync interface changes**: if you change public APIs, configuration fields, or example behavior, update `README.md`, `python/README.md`, and/or relevant examples accordingly.
- **Comments and docs**: public interfaces and critical control logic (especially safety strategy and unit conventions) should be clearly documented.

## Pre-commit Checks

The current `.pre-commit-config.yaml` enables the following checks:

- `pre-commit-hooks`
  - `trailing-whitespace`
  - `end-of-file-fixer`
  - `check-yaml`
  - `check-merge-conflict`
  - `check-added-large-files`
- `ruff` and `ruff-format` (Python lint/format)
- `clang-format` (C/C++ formatting)
- `cmakelint` (`CMakeLists.txt` checks)
- `shellcheck` (`.sh` script checks)
- `commit-check`
  - `check-message`
  - `check-branch`
  - `check-commit-signoff`

If pre-commit auto-fixes files, include those fixes in your commit.

## Commit Message Requirements

Your commit must satisfy both requirements below:

1. **Include Sign-off** (enforced by pre-commit):

```bash
git add .
git commit -s
```

2. **Follow Conventional Commits**:

```text
<type>(<scope>): <description>
```

Common `type` values: `feat`, `fix`, `docs`, `refactor`, `test`, `chore`.

## PR Requirements

- **Title format**: use Conventional Commits, consistent with commit messages.
- **Complete description**: explain motivation, key changes, validation method, and results.
- **Issue linkage**: if the PR fixes an issue, link it in the PR description.
- **Hardware-related changes**: explicitly describe test environment (arm variant, CAN interface, gripper/no gripper) and uncovered scenarios.
- **Major behavior changes**: if control logic, limit strategy, or default parameters change, provide migration/compatibility notes.