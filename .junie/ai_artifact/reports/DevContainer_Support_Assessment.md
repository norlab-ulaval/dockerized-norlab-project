# DevContainer Support Assessment for DNA/DN Development Pipeline

**Date**: 2026-04-04  
**Status**: Draft — Ready for AI Operator Review  
**Scope**: Option to run `dna` container as DevContainer for Super-Project development pipeline

---

## Table of Contents

1. [Executive Summary](#1-executive-summary)
2. [Background & Context](#2-background--context)
3. [What is a DevContainer?](#3-what-is-a-devcontainer)
4. [Current DNA Architecture Analysis](#4-current-dna-architecture-analysis)
5. [Compatibility Analysis](#5-compatibility-analysis)
6. [Integration Strategies](#6-integration-strategies)
7. [Recommended Approach](#7-recommended-approach)
8. [Implementation Outline](#8-implementation-outline)
9. [IDE Compatibility Matrix](#9-ide-compatibility-matrix)
10. [Risks & Mitigations](#10-risks--mitigations)
11. [Open Questions for AI Operator](#11-open-questions-for-ai-operator)

---

## 1. Executive Summary

Adding DevContainer support to the DNA/DN pipeline is **feasible** and would provide a first-class, IDE-native development experience for super-project users. The `project-develop` service is the natural DevContainer target — it already mounts the super-project source read-write and sets up the full ROS2/GPU environment.

The primary challenge is that DNA's compose orchestration is **dynamic**: it selects the correct platform-specific `docker-compose.run.<DEVICE>.yaml` at runtime and injects environment variables via the `dna` CLI. DevContainers require a **static** `devcontainer.json`. The recommended strategy is to introduce a dedicated `devcontainer.json` template (added to the super-project by `dna init`) that references the existing `project-develop` compose service, with DNA-managed env vars pre-resolved via a `devcontainer.json` `initializeCommand` hook that calls a new lightweight DNA helper script.

This approach:
- Requires **no changes** to the existing DNA compose stack or entrypoints.
- Is **additive** — DevContainer support is opt-in and does not affect existing workflows.
- Supports **VS Code**, **JetBrains Gateway**, **GitHub Codespaces**, and any other DevContainer-spec-compliant tool.

---

## 2. Background & Context

### Current Development Workflow

The current DNA development workflow for a super-project is:

```
dna build develop          # Build the project-develop Docker image
dna up                     # Start container (daemon) + attach interactively
dna attach                 # Re-attach to running container
```

IDE integration today (documented in `documentation/ide_integration.md`) relies on:
- **PyCharm Professional**: SSH remote interpreter via `DN_SSH_SERVER_PORT` (default 2222) into the running container.
- **VS Code**: Implied via SSH or Docker extension, but no DevContainer config is provided.

### Use Case Being Assessed

> _Option to run dna container as DevContainer for Super-Project development pipeline (vs the deployment, slurm or CI) such that user can integrate dna to their preferred development workflow._

This means: a super-project developer should be able to open their project in an IDE (VS Code, JetBrains, etc.) and have the IDE automatically start and connect to the `project-develop` DNA container as a DevContainer, with full language server support, debugging, and terminal access — without needing to manually run `dna up` first.

---

## 3. What is a DevContainer?

The [Development Containers specification](https://containers.dev/) (devcontainer spec) is an open standard (originally from Microsoft, now community-governed) that defines how IDEs should start and connect to a containerized development environment.

### Key Components

| Component | Description |
|---|---|
| `devcontainer.json` | Configuration file declaring the container, features, IDE extensions, mounts, env vars, lifecycle hooks |
| `initializeCommand` | Shell command run on the **host** before the container starts |
| `postCreateCommand` | Shell command run **inside** the container after first creation |
| `postStartCommand` | Shell command run **inside** the container on every start |
| `postAttachCommand` | Shell command run **inside** the container on every attach |
| `features` | Reusable, self-contained units of installation code (e.g., add Python, ROS, CUDA tools) |
| `customizations` | IDE-specific settings (VS Code extensions, JetBrains plugins) |

### DevContainer Compose Integration

`devcontainer.json` supports referencing an existing `docker-compose.yml` via:

```json
{
  "dockerComposeFile": ["../path/to/docker-compose.yaml"],
  "service": "project-develop",
  "workspaceFolder": "/ros2_ws/src/my-project"
}
```

This is the key integration point with DNA's existing compose stack.

---

## 4. Current DNA Architecture Analysis

### 4.1 Compose Stack Structure

DNA uses a layered compose file architecture:

```
docker-compose.run.main.yaml          ← Defines services (project-develop, project-deploy, project-ci-tests, project-slurm)
docker-compose.run.<DEVICE>.yaml      ← Platform-specific config (linux-x86, darwin, jetson)
  └── extends: docker-compose.run.main.yaml
  └── user override: .dockerized_norlab/configuration/overrides/docker-compose.run.<DEVICE>.override.yaml
```

The platform-specific file is **selected at runtime** by `dna::up_and_attach` via `n2st::set_which_architecture_and_os`.

### 4.2 Environment Variable Injection

DNA injects environment variables from multiple sources, in precedence order:

1. `.dockerized_norlab/configuration/.env.dna` — super-project DNA config (committed)
2. `.dockerized_norlab/configuration/.env` — super-project main env (committed)
3. `.dockerized_norlab/configuration/.env.local` — machine-local overrides (not committed)
4. `src/lib/core/docker/.env.dna-internal` — DNA internal defaults
5. `src/lib/core/docker/.env.dna-internal.local` — DNA internal local overrides

Key runtime-injected variables include:
- `DN_CONTAINER_NAME`, `DN_PROJECT_GIT_NAME`, `DN_PROJECT_HUB`, `PROJECT_TAG`
- `SUPER_PROJECT_ROOT`, `DNA_ROOT`
- `IMAGE_ARCH_AND_OS`, `DN_HOST`, `DN_DOCKER_RUNTIME`
- `NVIDIA_VISIBLE_DEVICES`, `NVIDIA_DRIVER_CAPABILITIES`

### 4.3 Entrypoint Architecture

The `project-develop` entrypoint is **not** set in the compose file (`entrypoint: []` is explicitly set to empty). Instead, DNA's `up_and_attach` calls `docker compose exec` with the entrypoint path:

```bash
docker compose exec project-develop \
  /dockerized-norlab/project/project-develop/dn_entrypoint.init.bash \
  bash
```

This means the container starts with no entrypoint and the init script is run explicitly on attach. This is **compatible** with DevContainers, which also manage the container lifecycle separately from the entrypoint.

### 4.4 Volume Mounts (project-develop)

The `project-develop` service mounts:
- `${SUPER_PROJECT_ROOT}/` → `/ros2_ws/src/${DN_PROJECT_GIT_NAME}/` (rw) — **source code**
- `${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/entrypoints/` → `/entrypoints/` (ro)
- `${SUPER_PROJECT_ROOT}/.dockerized_norlab/dn_container_env_variable/` → `/dn_container_env_variable/` (rw)
- `artifact/`, `data/external_data/`, `data/repository_data/`, `data/shared_data/` (rw/ro)

The workspace folder for DevContainer should be `/ros2_ws/src/${DN_PROJECT_GIT_NAME}`.

---

## 5. Compatibility Analysis

### 5.1 What Works Natively

| DNA Feature | DevContainer Compatible? | Notes |
|---|---|---|
| `project-develop` service | ✅ Yes | Natural DevContainer target |
| Source volume mount (rw) | ✅ Yes | Already mounts super-project root |
| `entrypoint: []` | ✅ Yes | DevContainer manages lifecycle |
| `.env` file loading | ✅ Yes | `devcontainer.json` supports `envFile` |
| GPU access (linux-x86) | ✅ Yes | Via `runArgs` or `hostRequirements` |
| Multi-arch (darwin/arm64) | ✅ Yes | Docker Desktop handles transparently |
| Jetson (l4t/arm64) | ⚠️ Partial | DevContainer on Jetson requires remote DevContainer host setup |
| SSH server in container | ✅ Bonus | Still available for PyCharm SSH workflow |

### 5.2 Key Challenges

#### Challenge 1: Dynamic Compose File Selection

**Problem**: DNA selects `docker-compose.run.linux-x86.yaml` vs `docker-compose.run.darwin.yaml` at runtime. `devcontainer.json` requires a static file reference.

**Impact**: Medium — the platform-specific compose files differ mainly in GPU/display device mounts and `DN_HOST` env var.

**Mitigation options**:
- A) Provide a single `devcontainer.json` per platform (user selects at init time).
- B) Use `initializeCommand` to generate a resolved compose file before DevContainer starts.
- C) Create a new `docker-compose.run.devcontainer.yaml` that is platform-agnostic (uses conditional env vars).

#### Challenge 2: `SUPER_PROJECT_ROOT` and `DNA_ROOT` Resolution

**Problem**: These variables are resolved by DNA's `load_super_project_config.bash` at runtime. DevContainer needs them statically in `devcontainer.json`.

**Impact**: Low — `SUPER_PROJECT_ROOT` is always the super-project root (where `devcontainer.json` lives), and `DNA_ROOT` is the DNA installation path (known after `dna init`).

**Mitigation**: Use `${localWorkspaceFolder}` (DevContainer variable for host project root) and resolve `DNA_ROOT` via `initializeCommand`.

#### Challenge 3: Entrypoint Not Run Automatically

**Problem**: DNA's init entrypoint (`dn_entrypoint.init.bash`) is not set as the container entrypoint — it is called explicitly by `dna up`. DevContainer won't call it automatically.

**Impact**: Low — `postStartCommand` or `postAttachCommand` in `devcontainer.json` can call it.

**Mitigation**: Add `"postStartCommand": "/dockerized-norlab/project/project-develop/dn_entrypoint.init.bash true"` (non-interactive mode) to `devcontainer.json`.

#### Challenge 4: `PROJECT_TAG` Resolution

**Problem**: `PROJECT_TAG` is computed dynamically by DNA from git tags and branch info. It is required by the compose `image:` field.

**Impact**: Medium — without it, DevContainer cannot pull/reference the correct image.

**Mitigation**: Use `initializeCommand` to run a DNA helper that exports `PROJECT_TAG` to a `.env` file that `devcontainer.json` references, or hardcode `latest` as a fallback in the DevContainer compose override.

---

## 6. Integration Strategies

### Strategy A: `devcontainer.json` with `initializeCommand` Hook (Recommended)

Add a `devcontainer.json` template to the super-project (via `dna init`) that:
1. Uses `initializeCommand` to call a new `dna devcontainer prepare` helper that:
   - Resolves `PROJECT_TAG`, `DNA_ROOT`, `SUPER_PROJECT_ROOT`
   - Detects the host platform
   - Writes a resolved `.devcontainer/.env.devcontainer` file
2. References the existing platform-specific compose file (or a new devcontainer-specific one)
3. Uses `postStartCommand` to run the DNA init entrypoint

**Pros**: Minimal changes to existing DNA stack; leverages existing compose files; fully dynamic.  
**Cons**: Requires a new `dna devcontainer` subcommand or helper script.

### Strategy B: Static `devcontainer.json` per Platform

Provide multiple `devcontainer.json` files (one per platform) generated by `dna init` based on detected host:
- `.devcontainer/linux-x86/devcontainer.json`
- `.devcontainer/darwin/devcontainer.json`

**Pros**: Simple, no dynamic resolution needed.  
**Cons**: Multiple files to maintain; user must select correct one; breaks if platform changes.

### Strategy C: New `docker-compose.run.devcontainer.yaml`

Create a new compose file specifically for DevContainer use that:
- Is platform-agnostic (no GPU-specific device mounts by default)
- Uses `${localEnv:...}` DevContainer variable substitution for env vars
- Extends `docker-compose.run.main.yaml`

**Pros**: Clean separation; single `devcontainer.json` for all platforms.  
**Cons**: Duplicates some compose logic; GPU access requires additional configuration.

### Strategy D: Leverage Existing SSH Server (Minimal Change)

Use the existing SSH server in the container (`DN_SSH_SERVER_PORT=2222`) with VS Code's Remote-SSH extension or JetBrains Gateway — no DevContainer spec needed.

**Pros**: Already documented; zero new code.  
**Cons**: Not a true DevContainer experience; requires manual `dna up` first; no IDE auto-start.

---

## 7. Recommended Approach

**Strategy A** (with elements of Strategy C) is recommended:

1. **New compose file**: `docker-compose.run.devcontainer.yaml` — a platform-agnostic compose file extending `docker-compose.run.main.yaml`, with GPU access controlled by env vars (opt-in via `.env.local`).

2. **New `devcontainer.json` template**: Added to super-project at `.devcontainer/devcontainer.json` by `dna init`. References the new devcontainer compose file.

3. **New DNA helper**: `dna devcontainer` subcommand (or internal script) that prepares the DevContainer environment (resolves tags, writes env file).

4. **Lifecycle hooks** in `devcontainer.json`:
   - `initializeCommand`: calls DNA helper to resolve env vars
   - `postStartCommand`: runs `dn_entrypoint.init.bash` non-interactively
   - `postAttachCommand`: runs `dn_entrypoint.attach.callback.bash`

5. **Patch**: Add a config scheme patch to add `.devcontainer/` to existing super-projects.

---

## 8. Implementation Outline

### Phase 1: Core DevContainer Support

#### 8.1 New Compose File

**File**: `src/lib/core/docker/docker-compose.run.devcontainer.yaml`

```yaml
# DevContainer-specific compose — platform-agnostic, for IDE DevContainer integration
x-devcontainer-common: &devcontainer-common
  entrypoint: []
  container_name: ${DN_CONTAINER_NAME:?err}
  environment:
    DN_HOST: ${DN_HOST:-linux/x86}
    DN_ENTRYPOINT_TRACE_EXECUTION: ${DN_ENTRYPOINT_TRACE_EXECUTION:-false}
    DN_CONTAINER_NAME: ${DN_CONTAINER_NAME:?err}
    DN_ACTIVATE_POWERLINE_PROMT: ${DN_ACTIVATE_POWERLINE_PROMT:-false}
    IS_TEAMCITY_RUN: false
    NVIDIA_VISIBLE_DEVICES: ${NVIDIA_VISIBLE_DEVICES:-void}
    NVIDIA_DRIVER_CAPABILITIES: ${NVIDIA_DRIVER_CAPABILITIES:-}
  env_file:
    - path: ${SUPER_PROJECT_ROOT:?err}/.dockerized_norlab/configuration/.env.dna
      required: true
    - path: ${DNA_ROOT:?err}/src/lib/core/docker/.env.dna-internal
      required: true
    - path: ${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/.env
      required: true
    - path: ${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/.env.local
      required: false
    - path: ${SUPER_PROJECT_ROOT}/.devcontainer/.env.devcontainer
      required: false   # Written by initializeCommand
  tty: true
  stdin_open: true
  network_mode: host
  pid: host
  ipc: host
  init: true
  runtime: ${DN_DOCKER_RUNTIME:-runc}

services:
  project-develop:
    extends:
      service: project-develop
      file: docker-compose.run.main.yaml
    <<: *devcontainer-common
    volumes:
      - ${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/entrypoints/:/entrypoints/:ro
      - ${SUPER_PROJECT_ROOT}/.dockerized_norlab/dn_container_env_variable/:/dn_container_env_variable/:rw
      - ${SUPER_PROJECT_ROOT}/:/ros2_ws/src/${DN_PROJECT_GIT_NAME}/:rw
      - ${SUPER_PROJECT_ROOT}/artifact/:/ros2_ws/src/${DN_PROJECT_GIT_NAME}/artifact/:rw
      - ${SUPER_PROJECT_ROOT}/data/external_data/:/ros2_ws/src/${DN_PROJECT_GIT_NAME}/data/external_data/:rw
      - ${SUPER_PROJECT_ROOT}/data/repository_data/:/ros2_ws/src/${DN_PROJECT_GIT_NAME}/data/repository_data/:rw
      - ${DNA_HOST_SHARED_DATA_PATH:-${SUPER_PROJECT_ROOT}/data/shared_data/}:/ros2_ws/src/${DN_PROJECT_GIT_NAME}/data/shared_data/:ro
```

#### 8.2 DevContainer Template

**File**: `src/lib/template/.devcontainer/devcontainer.json`

```json
{
  "name": "${localEnv:DN_PROJECT_GIT_NAME} DNA DevContainer",
  "dockerComposeFile": [
    "${localEnv:DNA_ROOT}/src/lib/core/docker/docker-compose.run.devcontainer.yaml"
  ],
  "service": "project-develop",
  "workspaceFolder": "/ros2_ws/src/${localEnv:DN_PROJECT_GIT_NAME}",

  "initializeCommand": "dna devcontainer prepare",

  "postStartCommand": "/dockerized-norlab/project/project-develop/dn_entrypoint.init.bash true || true",
  "postAttachCommand": "source /dna-lib-container-tools/entrypoints/entrypoint_helper.common.bash && source /entrypoints/project-develop/dn_entrypoint.attach.callback.bash || true",

  "remoteUser": "${localEnv:DN_PROJECT_USER}",

  "customizations": {
    "vscode": {
      "extensions": [
        "ms-python.python",
        "ms-python.pylance",
        "ms-iot.vscode-ros",
        "ms-vscode.cpptools",
        "twxs.cmake",
        "ms-vscode.cmake-tools"
      ],
      "settings": {
        "python.defaultInterpreterPath": "/usr/local/bin/python3",
        "python.terminal.activateEnvironment": true,
        "ros.distro": "${localEnv:ROS_DISTRO}"
      }
    },
    "jetbrains": {
      "plugins": []
    }
  },

  "features": {},

  "mounts": [],

  "runArgs": []
}
```

**File**: `src/lib/template/.devcontainer/devcontainer.override.json.example`

```json
{
  "// GPU access (linux-x86 with NVIDIA)": "Uncomment runArgs below to enable GPU",
  "runArgs": [
    "--runtime=nvidia",
    "--gpus=all"
  ]
}
```

#### 8.3 DNA Helper Script

**File**: `src/lib/core/utils/devcontainer_prepare.bash`

Responsibilities:
- Source `load_super_project_config.bash` to resolve all DNA env vars
- Detect host platform (`n2st::set_which_architecture_and_os`)
- Resolve `PROJECT_TAG` (same logic as `dna build`)
- Write `.devcontainer/.env.devcontainer` with resolved values:
  - `PROJECT_TAG`
  - `DNA_ROOT`
  - `SUPER_PROJECT_ROOT`
  - `DN_HOST`
  - `DN_DOCKER_RUNTIME`
  - `NVIDIA_VISIBLE_DEVICES` / `NVIDIA_DRIVER_CAPABILITIES` (if GPU detected)
- Exit 0 on success

#### 8.4 New `dna devcontainer` Subcommand

**File**: `src/lib/commands/devcontainer.bash`

```
dna devcontainer [SUBCOMMAND]

Subcommands:
  prepare    Resolve DNA env vars and write .devcontainer/.env.devcontainer
             (called automatically by devcontainer.json initializeCommand)
  open       Open the super-project in VS Code as a DevContainer (calls 'code .')
  status     Show DevContainer status
```

#### 8.5 Patch for Existing Super-Projects

Add a new config scheme patch (`config_scheme_<N>to<N+1>.bash`) that:
- Adds `.devcontainer/devcontainer.json` from template if missing
- Adds `.devcontainer/.env.devcontainer` to `.gitignore`

### Phase 2: Enhanced IDE Support

- JetBrains Gateway integration guide (uses same DevContainer spec)
- GitHub Codespaces compatibility (requires `devcontainer.json` at repo root or `.devcontainer/`)
- GPU feature toggle via `devcontainer.json` `features` or `runArgs`

---

## 9. IDE Compatibility Matrix

| IDE / Tool | DevContainer Support | Notes |
|---|---|---|
| **VS Code** | ✅ Full | Via `ms-vscode-remote.remote-containers` extension |
| **JetBrains Gateway** | ✅ Full | Native DevContainer support since 2023.1 |
| **JetBrains IDEs (local)** | ✅ Full | Via Gateway or built-in DevContainer support |
| **GitHub Codespaces** | ✅ Full | Requires `devcontainer.json` at root or `.devcontainer/` |
| **Gitpod** | ⚠️ Partial | Uses `.gitpod.yml` but can reference DevContainer |
| **PyCharm (SSH)** | ✅ Existing | Current workflow unchanged; DevContainer is additive |
| **Neovim / other** | ⚠️ Via devcontainer CLI | `devcontainer` CLI can be used headlessly |

---

## 10. Risks & Mitigations

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| `PROJECT_TAG` not resolved before DevContainer starts | Medium | High | `initializeCommand` runs `dna devcontainer prepare` synchronously |
| GPU access broken on linux-x86 | Medium | Medium | Document `runArgs` override; provide `.override.json.example` |
| Jetson (l4t/arm64) not supported | Low | Low | Out of scope for Phase 1; document limitation |
| `DNA_ROOT` not in PATH when `initializeCommand` runs | Medium | High | `initializeCommand` uses full path or checks PATH; document prerequisite |
| DevContainer conflicts with existing `dna up` workflow | Low | Low | DevContainer is additive; existing workflow unchanged |
| `network_mode: host` incompatible with some DevContainer hosts | Low | Medium | Document; provide override example |
| Windows host support | Low | Low | Not a stated requirement; document as unsupported |

---

## 11. Open Questions for AI Operator

1. **Scope of Phase 1**: Should the initial implementation target VS Code only, or all DevContainer-spec-compliant IDEs simultaneously?

2. **`dna devcontainer` subcommand**: Should this be a full new subcommand (like `dna up`, `dna build`) or an internal helper script only called by `initializeCommand`?

3. **GPU access default**: Should GPU access be **opt-in** (default off, user adds `runArgs`) or **opt-out** (default on, user removes `runArgs`)? Opt-in is safer for cross-platform compatibility.

4. **`devcontainer.json` location**: Should it be at `.devcontainer/devcontainer.json` (standard) or at the super-project root `.devcontainer.json`? The `.devcontainer/` directory is preferred as it allows multiple configurations.

5. **Config scheme version bump**: Should DevContainer support trigger a `DNA_RELEASE_CONFIG_SCHEME_VERSION` increment and a patch script for existing super-projects?

6. **Codespaces support**: Is GitHub Codespaces a target use case? It requires the image to be publicly pullable or built in the cloud, which may conflict with private DN images.

7. **`postStartCommand` entrypoint**: The `dn_entrypoint.init.bash` script currently expects to be called by `docker compose exec` (interactive). Should a non-interactive mode flag be added, or should a separate `dn_entrypoint.devcontainer.bash` be created?

---

## References

- [Development Containers Specification](https://containers.dev/)
- [VS Code DevContainers documentation](https://code.visualstudio.com/docs/devcontainers/containers)
- [JetBrains DevContainer support](https://www.jetbrains.com/help/idea/connect-to-devcontainer.html)
- [GitHub Codespaces DevContainer](https://docs.github.com/en/codespaces/setting-up-your-project-for-codespaces/adding-a-dev-container-configuration)
- DNA `documentation/ide_integration.md` — existing IDE integration guide
- DNA `src/lib/core/docker/docker-compose.run.linux-x86.yaml` — reference compose for `project-develop`
- DNA `src/lib/core/execute/up_and_attach.bash` — DNA container lifecycle management
