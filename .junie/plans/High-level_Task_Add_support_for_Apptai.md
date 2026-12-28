### Exhaustive Plan: Adding Apptainer Support to DNA Slurm Logic

---

#### Task 0 — Constraints and Design Principles

> ⚠️ These constraints were established after initial analysis and **supersede** any conflicting details in Tasks 1–6.

1. **Apptainer must NOT run on macOS** — `dna` must remain macOS-compatible. Apptainer is Linux-only and is not supported on macOS. DNA's role is to **locally build and save** an Apptainer-compatible Docker tar archive (targeting `linux/amd64`), which is then transferred to the remote HPC server where Apptainer runs.
2. **Local DNA workflow** = build Docker image → save as `.tar` archive (with `linux/amd64` platform target) → transfer to HPC → HPC converts `.tar` → `.sif` and runs it.
3. **CLI pattern** — Apptainer support is exposed via a `--apptainer <server-profile>` flag on existing commands:
   - `dna build slurm --apptainer valeria` — build a `linux/amd64` Docker image and save as tar archive
   - `dna run slurm --apptainer valeria` — output/generate the Apptainer mirror command for the target HPC server (does NOT execute `apptainer` locally)
   - The `<server-profile>` argument (e.g., `valeria`) selects the HPC server configuration profile.
4. **No `dna apptainer` command group** — the previous plan's `dna apptainer build/run/generate-script/config` sub-command group is replaced by the `--apptainer <profile>` flag pattern on existing commands.
5. **HPC server flexibility** — the slurm logic must support three server archetypes:
   - **Mamba** (NorLab): Docker runtime, DNA can run on server, existing workflow applies
   - **Valeria**: Apptainer runtime, DNA does NOT run on server, standalone scripts required
   - **Compute Canada / generic**: Apptainer runtime, no DNA on server, standalone scripts required
6. **`a2g_config.yml` is NOT a DNA config file** — it is a development/AI-agent configuration file. DNA runtime configuration belongs in `.env.dna` or server-profile env files (e.g., `.env.valeria`).

---

#### Task 1 — Codebase Analysis Summary

The current slurm pipeline is fully Docker/docker-compose based and consists of:

| Component | File | Role |
|---|---|---|
| Image definition | `src/lib/core/docker/Dockerfile.run-slurm` | Multi-stage build: pre-condition checks, numba cache, entrypoint setup, project copy, ownership validation |
| Runtime config | `src/lib/core/docker/docker-compose.run.slurm.yaml` | Extends `run.main.yaml`; sets env vars (`DN_PROJECT_USER`, `CUDA_VISIBLE_DEVICES`, X11, etc.), volumes, `network_mode: host`, `pid: host`, `ipc: host`, `security_opt`, `cap_add`, `runtime: nvidia\|runc` |
| Base image ref | `src/lib/core/docker/docker-compose.run.main.yaml` | Defines `project-slurm` image as `${DN_PROJECT_HUB}/${DN_PROJECT_IMAGE_NAME}-slurm:${PROJECT_TAG}` |
| Execution engine | `src/lib/core/execute/run.slurm.bash` | Orchestrates: build core+slurm images → configure GPU → `docker compose run --rm --detach` → `docker wait`/`docker logs` → teardown |
| Build engine | `src/lib/core/execute/build.all.bash` | Uses `dna::excute_compose` to run `docker compose build` |
| Compose executor | `src/lib/core/utils/execute_compose.bash` | Assembles compose flags, handles overrides, executes `docker compose` |
| GPU config | `src/lib/core/utils/cuda_tools.bash` | Sets `NVIDIA_VISIBLE_DEVICES`, `DN_DOCKER_RUNTIME`, tests torch compat |
| Archive creation | `src/lib/commands/save.bash` | `docker image save --output` (produces `.tar`) |
| Job templates | `src/lib/template/slurm_jobs/slurm_job.*.bash` | SBATCH scripts that call `dna run slurm` |
| Entrypoint | `src/lib/core/docker/container-tools/entrypoints/project-slurm/dn_entrypoint.init.bash` | Sources DN libs, runs user callbacks, executes `python3 "$@"` |
| Env vars | `src/lib/core/docker/.env.dna-internal` | Sets `DN_PROJECT_USER`, `DN_PROJECT_UID/GID`, image tags, compose config |
| Overrides | `src/lib/template/.dockerized_norlab/configuration/overrides/docker-compose.run.slurm.override.yaml` | Empty placeholder |

**Key observations:**
- `dna save` already produces Docker tar archives compatible with Apptainer's `docker-archive:` bootstrap agent
- The slurm entrypoint (`dn_entrypoint.init.bash`) is defined via Dockerfile `ENTRYPOINT` + `CMD` — Apptainer handles these via `%runscript` / `--app` or explicit `apptainer exec` invocation
- All runtime configuration (volumes, env, network, GPU) is currently expressed in docker-compose YAML

---

#### Task 2 — Docker vs Docker-Compose vs Apptainer Compatibility

##### Feature Mapping

| Docker Compose Feature | Apptainer Equivalent | Notes |
|---|---|---|
| `image:` | SIF file from `apptainer build ... docker-archive:<tar>` | Must be pre-built |
| `environment:` | `--env KEY=VAL` or `--env-file` | Direct mapping; Apptainer also auto-imports `APPTAINERENV_*` prefixed host vars |
| `volumes:` (bind mounts) | `--bind /host:/container[:ro]` | Direct mapping |
| `network_mode: host` | Default in Apptainer (always host network) | No action needed |
| `pid: host` | Default in Apptainer (shares host PID ns) | No action needed |
| `ipc: host` | Default in Apptainer (shares host IPC ns) | No action needed |
| `runtime: nvidia` | `--nv` flag | Automatically sets up NVIDIA GPU access |
| `NVIDIA_VISIBLE_DEVICES` | `CUDA_VISIBLE_DEVICES` (Slurm sets this) | Apptainer `--nv` + Slurm `--gres=gpu` handles GPU assignment |
| `security_opt: seccomp=unconfined` | Not needed (Apptainer doesn't use seccomp by default) | N/A |
| `cap_add: SYS_PTRACE, SYS_NICE` | `--add-caps CAP_SYS_PTRACE,CAP_SYS_NICE` (requires `allow setuid = yes` or `--fakeroot`) | May require admin config in `apptainer.conf` |
| `init: true` | Not directly supported; use `tini` inside container or handle signals in entrypoint | Minor issue |
| `tty: false` / `stdin_open: false` | Default for `apptainer exec` | No action needed |
| `ENTRYPOINT` | Preserved in SIF; invoked via `apptainer run` | `apptainer exec` bypasses ENTRYPOINT |
| `CMD` | Preserved as default `%runscript` args | Overridden by user-supplied args |
| `env_file:` | `--env-file` (single file) | Must merge multiple env files or pass multiple `--env-file` flags |
| `WORKDIR` | Apptainer `--pwd /path` | Explicit flag needed |
| `USER` | Apptainer always runs as host user (maps UID/GID) | `DN_PROJECT_USER` must match host user on HPC |
| `--rm` | Default (SIF is read-only, nothing to clean) | No action needed |
| `--detach` | Use shell backgrounding (`&`) + `wait` | Different pattern |

##### Key Compatibility Issues

1. **User namespace**: Apptainer runs as the calling user (no root inside container by default). `Dockerfile.run-slurm` switches `USER ${DN_PROJECT_USER}` which aligns well, but buildtime `root` operations won't execute at runtime.
2. **ENTRYPOINT/CMD**: `apptainer run <sif>` invokes the Docker `ENTRYPOINT`+`CMD`. `apptainer exec <sif> <cmd>` bypasses `ENTRYPOINT`. The current entrypoint (`dn_entrypoint.init.bash`) handles library loading, PYTHONPATH, and callbacks — it must be explicitly invoked in the Apptainer `exec` flow.
3. **Writable filesystem**: Apptainer SIF is read-only. Directories needing writes (`/tmp/numba_cache`, artifact dirs) must be bind-mounted or use `--writable-tmpfs`.
4. **Environment variable resolution**: Docker-compose interpolates `.env` files at compose-time. Apptainer needs these passed explicitly via `--env-file` or `--env`.
5. **`decomposerize` approach**: While technically possible, `decomposerize` (npm tool) converts compose→docker run, not compose→apptainer. It adds a fragile dependency. A native bash translation is more robust and maintainable.

---

#### Task 3 — Investigated Solutions

##### Solution A: Native Apptainer Command Generation (RECOMMENDED)

Build a parallel execution path in DNA that:
1. Extends `dna build slurm --apptainer <profile>` to produce a `linux/amd64` Docker tar archive and a `build_sif.sh` helper script (run on HPC, not locally)
2. Extends `dna save --apptainer <profile>` to include Apptainer metadata and the `build_sif.sh` helper script alongside the tar
3. Extends `dna run slurm --apptainer <profile>` to **generate** (not execute) the equivalent `apptainer exec` command/standalone script for the target HPC server
4. Uses a dedicated `.env.<profile>` (e.g., `.env.valeria`) for HPC server-specific env overrides; DNA runtime config in `.env.dna` only

> ✅ Updated to reflect constraint: no `dna apptainer` command group; `--apptainer <profile>` flag on existing commands; `apptainer` never invoked locally.

**Pros**: No external dependencies, full control, maintainable, testable
**Cons**: Must maintain translation logic

##### Solution B: Use `decomposerize` CLI

Convert `docker-compose.run.slurm.yaml` → `docker run` → manually translate to `apptainer exec`.

**Pros**: Leverages existing tool
**Cons**: npm dependency, two-step translation still needed, fragile for complex compose files with extends/env_file, not well-maintained

##### Solution C: Separate Apptainer Definition File

Create a native Apptainer `.def` file instead of using `docker-archive:` bootstrap.

**Pros**: Native Apptainer
**Cons**: Duplicates Dockerfile logic, double maintenance burden, loses Docker ecosystem compatibility

**Recommendation**: **Solution A** — Native Apptainer command generation with `docker-archive:` bootstrap for image conversion.

---

#### Task 4 — Exhaustive Implementation Plan

##### Phase 1: Core Infrastructure

**1.1 Add Apptainer utility library** — `src/lib/core/utils/apptainer_tools.bash`

New functions:
- `dna::check_apptainer_available` — Verify `apptainer` CLI is installed (local or remote)
- `dna::docker_tar_to_sif` — Convert docker tar archive to SIF: `apptainer build <name>.sif docker-archive:<name>.tar`
- `dna::compose_to_apptainer_flags` — Parse `docker-compose.run.slurm.yaml` and generate equivalent apptainer flags:
  - Map `volumes:` → `--bind` flags (handle `:ro`/`:rw`)
  - Map `environment:` → `--env` flags
  - Map `env_file:` → resolve and merge into `--env-file` or individual `--env` flags
  - Map `runtime: nvidia` → `--nv` flag
  - Map `cap_add:` → `--add-caps` (if supported by HPC admin config)
  - Set `--pwd` from Dockerfile `WORKDIR`
  - Handle `--writable-tmpfs` for temp directories
- `dna::generate_apptainer_env_file` — Merge multiple docker-compose `env_file:` entries into a single Apptainer-compatible env file, resolving variable interpolation
- `dna::configure_apptainer_gpu` — Apptainer GPU configuration (simpler than Docker: just `--nv` when NVIDIA GPU available)

**Implementation details:**
```bash
# Core translation function signature
function dna::compose_to_apptainer_flags() {
    local compose_file="$1"
    local service="$2"
    local sif_path="$3"
    declare -a apptainer_flags=()
    
    # Parse volumes → --bind
    # Parse environment → --env  
    # Parse env_file → --env-file (merged)
    # Check runtime → --nv
    # Set --pwd from WORKDIR
    # Add --writable-tmpfs
    
    echo "${apptainer_flags[@]}"
}
```

**1.2 Add HPC server environment configuration**

- Create `src/lib/template/.dockerized_norlab/configuration/.env.valeria` template:
  ```
  # Valeria HPC-specific environment overrides
  # These replace variables normally set by DNA at runtime
  DN_HOST=linux/x86
  # DN_PROJECT_USER is auto-detected from host user on HPC
  # CUDA_VISIBLE_DEVICES is set by Slurm automatically
  APPTAINER_CACHEDIR=${HOME}/.apptainer/cache
  APPTAINER_TMPDIR=${SLURM_TMPDIR:-/tmp}
  ```
- Add `.env.valeria` to the `dna init` template copy logic in `src/lib/commands/init.bash`

**1.3 Add Apptainer configuration to DNA config** — `.env.dna` template

> ⚠️ `a2g_config.yml` is a development/AI-agent config file and must NOT be used for DNA runtime configuration.

- Add `DNA_HPC_RUNTIME` config option (`docker` | `apptainer`) to `.env.dna` template
- Add `DNA_HPC_SERVER_PROFILE` config option (default: `valeria`) — selects the HPC server profile (maps to `.env.<profile>` file)
- These options are set in the super project's `.dockerized_norlab/configuration/.env.dna`, not in `a2g_config.yml`

##### Phase 2: Command Implementation

> ⚠️ **CLI pattern reminder**: Apptainer support uses `--apptainer <profile>` flag on existing commands. There is NO `dna apptainer` command group. `apptainer` is never executed locally by DNA (macOS compatibility).

**2.1 Extend `dna build` command for Apptainer** — `src/lib/commands/build.bash`

Modifications to `dna::build_command`:
- Add `--apptainer <profile>` flag to `dna build slurm --apptainer <profile>`
- When `--apptainer <profile>` is set:
  - Force `--platform linux/amd64` on the Docker build (cross-platform build for HPC target)
  - After build, automatically invoke `dna save` to produce the `.tar` archive
  - Generate a `build_sif.sh` helper script (to be run on HPC server, NOT locally):
    ```bash
    #!/bin/bash
    # Auto-generated by: dna build slurm --apptainer <profile>
    # Run this script on the HPC server after transferring the tar archive
    apptainer build <name>.sif docker-archive:<name>.tar
    ```
  - Load the server profile `.env.<profile>` to apply any profile-specific build overrides

**2.2 Extend `dna save` command** — `src/lib/commands/save.bash`

Modifications to `dna::save_command`:
- Add `--apptainer <profile>` flag: `dna save --apptainer <profile> <dir>`
- When `--apptainer <profile>` is set:
  - Ensure the saved tar archive is `linux/amd64` compatible (re-tag or warn if platform mismatch)
  - Generate `build_sif.sh` helper script alongside the tar (NOT invoking `apptainer` locally)
  - Update `dna::create_save_metadata` to include Apptainer-related metadata:
    ```
    # Apptainer Information
    APPTAINER_PROFILE=<profile>
    APPTAINER_TARGET_PLATFORM=linux/amd64
    SIF_BUILD_CMD=apptainer build <name>.sif docker-archive:<name>.tar
    ```

**2.3 Add Apptainer slurm execution path** — `src/lib/core/execute/run.slurm.apptainer.bash`

New function `dna::run_slurm_apptainer`:
- Reuse CLI parsing from `run.slurm.bash`
- Skip Docker build/run steps entirely — this function **generates** the Apptainer command, it does NOT execute `apptainer` locally
- Load server profile `.env.<profile>` for HPC-specific configuration
- Locate SIF file reference (configurable path, default: `artifact/sif/`)
- **Output mode**: generate the equivalent `apptainer exec` command as a standalone script or print to stdout:
  ```bash
  apptainer exec \
      --nv \
      --bind ${SUPER_PROJECT_ROOT}/artifact/:${DN_PROJECT_PATH}/artifact/:rw \
      --bind ${SUPER_PROJECT_ROOT}/data/external_data/:${DN_PROJECT_PATH}/data/external_data/:rw \
      --bind ${SUPER_PROJECT_ROOT}/data/shared_data/:${DN_PROJECT_PATH}/data/shared_data/:ro \
      --bind ${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/entrypoints/:/entrypoints/:ro \
      --bind ${SUPER_PROJECT_ROOT}/.dockerized_norlab/dn_container_env_variable/:/dn_container_env_variable/:rw \
      --env-file <merged-env-file> \
      --pwd ${DN_PROJECT_PATH}/src \
      --writable-tmpfs \
      ${SIF_PATH} \
      /dockerized-norlab/project/project-slurm/dn_entrypoint.init.bash \
      "$@"
  ```
- Handle `ENTRYPOINT` explicitly: invoke `dn_entrypoint.init.bash` as the command argument to `apptainer exec` (since `apptainer exec` bypasses Docker `ENTRYPOINT`)
- For Valeria/Compute Canada profiles: output a self-contained `run_apptainer_<sjob-id>.sh` script (no DNA dependency on HPC server)
- For Mamba profile: can optionally invoke `dna run slurm` remotely via SSH if DNA is available on server

**2.4 Update `dna run` command routing** — `src/lib/commands/run.bash`

Modify `dna::run_command`:
- Add `--apptainer <profile>` flag to `dna run slurm`: `dna run slurm --apptainer <profile> <sjob-id> [python-args]`
- When `--apptainer <profile>` is set, route to `dna::run_slurm_apptainer` instead of `dna::run_slurm`
- `dna run slurm --apptainer <profile>` does NOT execute `apptainer` locally — it **generates and outputs** the Apptainer run command/script for use on the HPC server
- For Mamba server (Docker, DNA available on server): existing `dna run slurm` path unchanged
- For Valeria/Compute Canada (Apptainer, no DNA on server): `dna run slurm --apptainer <profile>` generates a standalone script

**2.5 Add Apptainer slurm job templates** — `src/lib/template/slurm_jobs/`

New templates:
- `slurm_job.apptainer.valeria.template.bash` — Valeria HPC Apptainer slurm job (standalone, no DNA on server)
- `slurm_job.apptainer.compute_canada.template.bash` — Compute Canada Apptainer slurm job (standalone, no DNA on server)
- `slurm_job.apptainer.hydra_template.bash` — Hydra-based Apptainer slurm job

Key design: these templates are **standalone** — they do NOT call `dna run slurm` on the HPC server. The `apptainer exec` command is embedded directly (generated by `dna run slurm --apptainer <profile>` locally and copied to HPC):
```bash
#!/bin/bash
#SBATCH --gres=gpu:1
#SBATCH --cpus-per-task=12
#SBATCH --time=0-24:00
#SBATCH --output=out/%x-%j.out

# ====Setup========================================================================================
DNA_SJOB_NAME="default"
SIF_PATH="${SIF_PATH:-./artifact/sif/<project-name>-slurm.sif}"

# Source HPC-specific env (no DNA dependency)
source .dockerized_norlab/configuration/.env.valeria 2>/dev/null || true

# ====Launch slurm job=============================================================================
# Standalone apptainer exec (generated by: dna run slurm --apptainer valeria)
apptainer exec \
    --nv \
    --bind ./artifact/:${DN_PROJECT_PATH}/artifact/:rw \
    --bind ./data/external_data/:${DN_PROJECT_PATH}/data/external_data/:rw \
    --env-file .dockerized_norlab/configuration/.env.valeria \
    --pwd ${DN_PROJECT_PATH}/src \
    --writable-tmpfs \
    "${SIF_PATH}" \
    /dockerized-norlab/project/project-slurm/dn_entrypoint.init.bash \
    "${python_arguments[@]}"
```

**2.6 Generate standalone Apptainer run scripts** — integrated into `dna run slurm --apptainer <profile>`

For HPC servers where DNA is not installed (Valeria, Compute Canada), `dna run slurm --apptainer <profile>` generates a self-contained bash script:
- Reads `docker-compose.run.slurm.yaml` and all env files
- Resolves all variable interpolation
- Outputs a standalone `run_apptainer_<sjob-id>.sh` script with all flags resolved
- This script is copied alongside the SIF to the HPC server — no DNA dependency required on HPC

##### Phase 3: Entrypoint and Dockerfile Adaptations

**3.1 Update `Dockerfile.run-slurm`** — Apptainer compatibility layer

Minimal changes needed since the image is built as Docker, converted to SIF:
- Ensure `/tmp/numba_cache` has world-writable permissions (already done: `chmod 777`)
- Ensure entrypoint script is executable and has correct shebang
- Consider adding a compatibility marker: `LABEL dna.apptainer.compatible=true`

**3.2 Update entrypoint for Apptainer compatibility** — `dn_entrypoint.init.bash`

Add Apptainer detection and adaptations:
```bash
# Detect Apptainer runtime
if [[ -n "${APPTAINER_CONTAINER}" ]] || [[ -n "${SINGULARITY_CONTAINER}" ]]; then
    DNA_RUNTIME="apptainer"
else
    DNA_RUNTIME="docker"
fi
```

Handle differences:
- Skip user-switching logic (Apptainer always runs as host user)
- Handle read-only filesystem gracefully (SIF is read-only)
- Adjust library sourcing paths if bind-mounted differently

##### Phase 4: Transfer and Deployment Tooling

**4.1 Add `dna deploy-hpc` command** (optional convenience) — `src/lib/commands/deploy_hpc.bash`

Automate the transfer pipeline:
```bash
dna deploy-hpc [OPTIONS] <hpc-server>
  --sif-path <path>          Path to SIF file
  --remote-path <path>       Remote destination path
  --transfer-method rsync|sftp|scp   (default: rsync)
```

Steps:
1. Verify SIF exists (or build from tar)
2. Transfer SIF to remote HPC server
3. Transfer project files (`.dockerized_norlab/`, `src/`, `data/`, etc.)
4. Optionally generate and transfer standalone run script

**4.2 Update `dna save` metadata** for Apptainer

Add to `meta.txt`:
```
# Apptainer Information
SIF_FILENAME=<name>.sif
APPTAINER_BUILD_CMD=apptainer build <name>.sif docker-archive:<name>.tar
```

##### Phase 5: Testing

**5.1 Unit Tests** — `tests/tests_bats/`

New test files:
- `test_apptainer_tools.bats` — Test `dna::compose_to_apptainer_flags`:
  - Verify volume → `--bind` translation (rw, ro, complex paths)
  - Verify environment → `--env` translation
  - Verify env_file merging
  - Verify GPU flag (`--nv`) generation
  - Verify `--pwd` generation
  - Verify `--writable-tmpfs` inclusion
  - Verify `--add-caps` generation from `cap_add`
  - Edge cases: empty volumes, missing env files, special characters in paths
- `test_apptainer_env_file_generation.bats` — Test `dna::generate_apptainer_env_file`:
  - Verify merging of multiple env files
  - Verify variable interpolation
  - Verify precedence order matches DNA env hierarchy
- `test_save_apptainer.bats` — Test `dna save --apptainer`:
  - Verify SIF conversion helper script generation (when apptainer not available locally)
  - Verify metadata file includes Apptainer info
- `test_run_slurm_apptainer_cli.bats` — Test CLI parsing for apptainer slurm run:
  - Verify `--apptainer` flag detection
  - Verify `--sif-path` flag
  - Verify argument passthrough

**5.2 Integration Tests (Dry-run)** — `tests/tests_dryrun_and_tests_scripts/`

- `test_dryrun_apptainer_command_generation.bash` — Verify the full apptainer command is correctly assembled without executing it:
  - Mock compose file parsing
  - Verify complete command string
  - Test with various configurations (GPU/no-GPU, multiple volumes, etc.)
- `test_dryrun_save_apptainer.bash` — Dry-run test of `dna save --apptainer` flow
- `test_dryrun_slurm_apptainer.bash` — Dry-run test of `dna run slurm --apptainer`

**5.3 Integration Tests (with mock)** — Using `dockerized-norlab-project-mock`

- Test full pipeline with mock super project:
  1. `dna build slurm` (existing)
  2. `dna save --apptainer <dir> deploy`
  3. Verify SIF builder script generated
  4. `dna run slurm --apptainer --dry-run` → verify command output

**5.4 Testing constraints**
- Apptainer is Linux-only; unit tests for command generation run on all platforms
- Integration tests requiring actual `apptainer` binary should be gated behind `command -v apptainer` check
- Use `--dry-run` mode extensively to test on macOS/darwin

##### Phase 6: Documentation

**6.1 Update DNA specialized guidelines** — `.junie/ai_agent_guidelines/guidelines/specialized_guidelines/guidelines.dna.md`

- Add `### Apptainer/HPC Mode` section describing the new workflow
- Update build modes table to include Apptainer variant
- Add Apptainer-specific troubleshooting

**6.2 Create Apptainer documentation** — `documentation/command/apptainer.md`

Contents:
- Overview: DNA + Apptainer workflow for HPC (macOS-compatible local workflow)
- Prerequisites (Apptainer on HPC server only; Docker + DNA locally on macOS)
- Quick start guide:
  1. Build locally (cross-platform): `dna build slurm --apptainer valeria`
  2. Generate Apptainer run script: `dna run slurm --apptainer valeria <sjob-id>` → outputs `run_apptainer_<sjob-id>.sh`
  3. Transfer to HPC: `rsync -av artifact/ user@valeria:/path/` (includes tar + `build_sif.sh` + run script)
  4. Build SIF on HPC: `bash build_sif.sh` (runs `apptainer build <name>.sif docker-archive:<name>.tar`)
  5. Submit job: `sbatch slurm_job.apptainer.valeria.template.bash`
- HPC server profiles reference (`.env.valeria`, `.env.compute_canada`, etc.)
- Configuration reference (`DNA_HPC_RUNTIME`, `DNA_HPC_SERVER_PROFILE` in `.env.dna`)
- Docker↔Apptainer mapping reference table
- Known limitations and workarounds
- ⚠️ Note: `apptainer` is never invoked by DNA locally — it is Linux/HPC-only

**6.3 Update existing documentation**

- `documentation/command/save.md` — Document `--apptainer` flag
- `documentation/command/run.md` — Document `--apptainer` flag for slurm
- `README.md` — Add Apptainer/HPC section to features list

##### Implementation Order (Dependency Graph)

```
Phase 1.1 (apptainer_tools.bash)
    ↓
Phase 1.2 (.env.valeria, .env.compute_canada) ─────────────────┐
    ↓                                                           │
Phase 1.3 (.env.dna template: DNA_HPC_RUNTIME,                 │
           DNA_HPC_SERVER_PROFILE — NOT in a2g_config.yml)     │
    ↓                                                           │
Phase 2.1 (build --apptainer <profile>: linux/amd64 +          │
           tar save + build_sif.sh generation)                  │
    ↓                                                           │
Phase 2.2 (save --apptainer <profile>: metadata + build_sif.sh)│
    ↓                                                           │
Phase 2.3 (run.slurm.apptainer.bash: generates apptainer       │
           command/script, does NOT run apptainer locally) ←───┘
    ↓
Phase 2.4 (run.bash routing: --apptainer <profile> flag)
    ↓
Phase 3.2 (entrypoint adaptation)
    ↓
Phase 2.5 (job templates: standalone, no DNA on HPC)
    ↓
Phase 2.6 (generate-script: integrated into run.slurm.apptainer.bash)
    ↓
Phase 5 (testing) ← can start unit tests after Phase 1.1
    ↓
Phase 6 (documentation)
    ↓
Phase 4 (deploy-hpc, optional)
```

##### Estimated Scope

| Phase | Files Modified | Files Created | Complexity | Key Constraint |
|---|---|---|---|---|
| 0 | — | — | — | Design constraints (no local apptainer, `--apptainer <profile>` CLI, no `a2g_config` for DNA) |
| 1 | 0 | 3-4 | Medium | `.env.<profile>` files; DNA config in `.env.dna` only |
| 2 | 3 (`build.bash`, `save.bash`, `run.bash`) | 3-4 | High | `--apptainer <profile>` flag; no local `apptainer` invocation |
| 3 | 2 (`Dockerfile.run-slurm`, `dn_entrypoint.init.bash`) | 0 | Low | Apptainer runtime detection inside container |
| 4 | 0 | 1 | Medium | Optional `dna deploy-hpc` convenience command |
| 5 | 0 | 5-7 | Medium | Tests run on macOS (no apptainer binary needed for command-gen tests) |
| 6 | 3-4 | 1-2 | Low | Docs reflect macOS-local + HPC-remote split |

**Total**: ~5-6 files modified, ~13-18 files created

> ✅ **Key architectural decision**: DNA runs on macOS and builds/saves `linux/amd64` Docker tar archives. Apptainer runs exclusively on the HPC server. DNA generates the Apptainer commands/scripts but never executes `apptainer` locally.
