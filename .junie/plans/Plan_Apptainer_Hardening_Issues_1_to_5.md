### Implementation/Refactoring Plan: Apptainer Hardening (Issues 1–5)

Based on the review report at
`.junie/ai_artifact/reports/Review_DNA_Apptainer_Code_vs_Apptainer_Docs.md`.

---

#### Overview

| Issue | Summary | Risk | Effort |
|-------|---------|------|--------|
| 1 | Add `--no-eval` flag + GPU/CPU resource logic | Medium | Low-Medium |
| 2 | Add `--cleanenv` + env var passthrough via `--env-file` | Medium | Medium |
| 3 | Add `--no-home` flag | Low-Medium | Low |
| 4 | Enforce `APPTAINER_TARGET_PLATFORM` from HPC profile | Low | Medium |
| 5 | Apptainer minimum version warning (simple echo) | Low | Low |

**Affected files (all issues):**

| Category | Files |
|----------|-------|
| Core utility | `src/lib/core/utils/apptainer_tools.bash` |
| Slurm templates | `src/lib/template/slurm_jobs/slurm_job.apptainer.valeria.template.bash` |
| | `src/lib/template/slurm_jobs/slurm_job.apptainer.compute_canada.template.bash` |
| | `src/lib/template/slurm_jobs/slurm_job.apptainer.mamba.template.bash` |
| | `src/lib/template/slurm_jobs/slurm_job.apptainer.hpc_hydra.template.bash` |
| HPC profiles | `src/lib/template/.dockerized_norlab/configuration/hpc_server_profile/.env.valeria` |
| | `src/lib/template/.dockerized_norlab/configuration/hpc_server_profile/.env.compute_canada` |
| | `src/lib/template/.dockerized_norlab/configuration/hpc_server_profile/.env.mamba` |
| Build/Save | `src/lib/commands/build.bash` |
| | `src/lib/commands/save.bash` |
| Tests | `tests/tests_bats/test_apptainer_tools.bats` |
| | `tests/tests_bats/test_save_apptainer.bats` |
| | `tests/tests_bats/test_run_slurm_apptainer_cli.bats` |
| | `tests/tests_dryrun_and_tests_scripts/dryrun_apptainer_command_generation.bash` |
| Docs | `documentation/command/apptainer.md` |
| | `documentation/command/run.md` |
| Guidelines | `.junie/ai_agent_guidelines/guidelines/specialized_guidelines/guidelines.dna.md` |

---

#### Issue 1: Add `--no-eval` Flag + GPU/CPU Resource Logic

**Problem:** Apptainer uses a shell interpreter to process environment variables on container
startup, which evaluates `$(...)`, backticks, and `$VAR` references inside `ENV` values.
Adding `--no-eval` makes environment variable handling match Docker/OCI behavior exactly.

**Additional concern:** The current `--nv` flag is hardcoded unconditionally. Not all HPC jobs
require GPU resources (e.g., data preprocessing, CPU-only inference). The `--nv` flag should
be conditional based on a GPU configuration variable in the HPC profile.

**Reference:** <https://apptainer.org/docs/user/latest/docker_and_oci.html> — "Environment Variable
Propagation" section; <https://apptainer.org/docs/user/latest/gpu.html> — GPU support.

##### GPU/CPU Resource Assessment

**Current state:** `--nv` is hardcoded in both `dna::get_apptainer_slurm_exec_flags` and all
4 slurm job templates. Docker-based slurm uses `DN_DOCKER_RUNTIME` (set by `cuda_tools.bash`)
to conditionally enable NVIDIA runtime.

**Assessment:** For the Apptainer path, GPU support should be controlled by a profile-level
variable `APPTAINER_ENABLE_GPU` in the HPC dotenv files. This approach is:
- **Simpler** than runtime GPU detection (which would require `apptainer` to be present locally).
- **Explicit** — users declare GPU intent per HPC profile.
- **Flexible** — users can create GPU and CPU-only profiles for the same HPC server.

Per the Apptainer GPU docs, `--nv` requires NVIDIA drivers on the host and bind-mounts them
into the container. On CPU-only nodes or CPU-only jobs, `--nv` would either fail or produce
warnings. Omitting `--nv` on CPU-only runs is both correct and cleaner.

##### Implementation

**1.1 — HPC profile dotenv files**

Add `APPTAINER_ENABLE_GPU` to all 3 HPC profiles:

```bash
# ....GPU configuration............................................................................
# Set to 'true' to enable GPU support (--nv flag for NVIDIA GPUs)
# Set to 'false' for CPU-only jobs (no --nv flag)
APPTAINER_ENABLE_GPU=true
```

Default values per profile:
- `.env.valeria`: `true` (GPU cluster)
- `.env.compute_canada`: `true` (typically GPU jobs, but user may override)
- `.env.mamba`: `true` (GPU cluster)

**1.2 — `dna::get_apptainer_slurm_exec_flags` in `apptainer_tools.bash`**

Add `--no-eval` unconditionally; make `--nv` conditional on `APPTAINER_ENABLE_GPU`:

```bash
# Current (line ~202):
  declare -a flags=()
  # GPU support (equivalent to runtime: nvidia in compose)
  flags+=("    --nv \\")

# After:
  declare -a flags=()
  # Disable shell evaluation of environment variables (match Docker/OCI behavior)
  flags+=("    --no-eval \\")

  # GPU support — conditional on profile configuration
  # Equivalent to runtime: nvidia in docker-compose (Docker path)
  if [[ "${APPTAINER_ENABLE_GPU:-true}" == "true" ]]; then
      flags+=("    --nv \\")
  fi
```

**1.3 — All 4 slurm job templates**

Add `--no-eval \` unconditionally; make `--nv \` conditional:

```bash
# Current:
apptainer exec \
    --nv \

# After:
apptainer exec \
    --no-eval \
$( [[ "${APPTAINER_ENABLE_GPU:-true}" == "true" ]] && echo "    --nv \\" )
```

Alternatively, for better readability in the template, use a variable:

```bash
# ====GPU configuration============================================================================
NV_FLAG=""
if [[ "${APPTAINER_ENABLE_GPU:-true}" == "true" ]]; then
    NV_FLAG="--nv"
fi

apptainer exec \
    --no-eval \
    ${NV_FLAG} \
    ...
```

Files:
- `slurm_job.apptainer.valeria.template.bash`
- `slurm_job.apptainer.compute_canada.template.bash`
- `slurm_job.apptainer.mamba.template.bash`
- `slurm_job.apptainer.hpc_hydra.template.bash`

##### Testing

- Update `test_apptainer_tools.bats`: assert `--no-eval` is present in
  `dna::get_apptainer_slurm_exec_flags` output.
- Add test: when `APPTAINER_ENABLE_GPU=true`, assert `--nv` is present.
- Add test: when `APPTAINER_ENABLE_GPU=false`, assert `--nv` is **not** present.
- Update `dryrun_apptainer_command_generation.bash`: verify `--no-eval` appears in generated
  scripts and printed commands.

##### Documentation

- `apptainer.md`: Add `--no-eval` to the "Apptainer Exec Flags" table/section with explanation
  that it prevents shell evaluation of Docker `ENV` values.
- `apptainer.md`: Document `APPTAINER_ENABLE_GPU` in the HPC profile configuration table,
  explaining that it controls the `--nv` flag and defaults to `true`. Note that CPU-only jobs
  should set `APPTAINER_ENABLE_GPU=false` in their profile.

---

#### Issue 2: Add `--cleanenv` + Environment Variable Passthrough via `--env-file`

**Problem:** Apptainer propagates most host environment variables into the container by default.
Docker does not. HPC user shell variables (e.g., `PYTHONPATH`, `LD_LIBRARY_PATH`, `CUDA_HOME`
from module systems) can leak in and override the container's Docker `ENV` values.

**Solution:** Add `--cleanenv` flag and use the existing HPC profile dotenv files via
`--env-file` to pass through required environment variables. This leverages the existing
`hpc_server_profile/.env.<profile>` files already used by DNA, making the approach less
error-prone and simpler to maintain than manually adding individual `--env` flags. Only
variables that are runtime-dynamic (SLURM-assigned, not known at config time) need explicit
`--env` passthrough.

**Reference:** <https://apptainer.org/docs/user/latest/docker_and_oci.html> — "Environment Variable
Propagation" section.

##### Environment Variable Strategy

Source: `docker-compose.run.slurm.yaml` lines 23–39 (`environment:` block).

**Approach:** Consolidate all static environment variables into the HPC profile dotenv file
(already passed via `--env-file`). Only pass truly dynamic runtime variables via `--env`.

| Docker Compose `environment:` var | Strategy | Notes |
|------------------------------------|----------|-------|
| `IS_SLURM_RUN: ${IS_SLURM_RUN:-false}` | Via `--env-file` (HPC profile) | Already present in profiles |
| `DN_HOST: 'linux/x86'` | Via `--env-file` (HPC profile) | Already present in profiles |
| `DN_PROJECT_USER: ${DN_PROJECT_USER:?err}` | Via `--env-file` (HPC profile) | Already present in profiles |
| `DN_CONTAINER_NAME: ...-slurm${DNA_SJOB_NAME}` | Via `--env-file` (HPC profile) | Add to profiles with template pattern |
| `DN_ENTRYPOINT_TRACE_EXECUTION` | Via `--env-file` (HPC profile) | Already present in profiles |
| `DN_ACTIVATE_POWERLINE_PROMT: false` | Via `--env-file` (HPC profile) | Already present in profiles |
| `IS_TEAMCITY_RUN: ${IS_TEAMCITY_RUN:-false}` | Via `--env-file` (HPC profile) | Already present in profiles |
| `CUDA_VISIBLE_DEVICES` | Via `--env` (runtime) | Slurm-assigned GPU — dynamic, not known at config time |
| `DISPLAY: ${DISPLAY:-":0"}` | Skip | Not applicable on HPC (no X11 display) |
| `QT_X11_NO_MITSHM: 1` | Skip | Not applicable on HPC (no X11) |
| `XAUTHORITY: /tmp/.docker.xauth` | Skip | Not applicable on HPC (no X11) |

**Slurm runtime variables** — these are assigned dynamically by the SLURM scheduler and must
be passed via `--env`:

| Slurm variable | Reason |
|----------------|--------|
| `SLURM_JOB_ID` | Job identification, logging |
| `SLURM_TMPDIR` | High-speed local scratch (Compute Canada, Valeria) |
| `SLURM_JOB_NAME` | Job name reference |
| `SLURM_NODELIST` | Node allocation info |

##### Implementation

**2.1 — HPC profile dotenv files**

The profiles already contain most required static vars (`DN_PROJECT_USER`, `DN_HOST`,
`IS_SLURM_RUN`, etc.) and are already passed via `--env-file` in
`dna::get_apptainer_slurm_exec_flags`. Add the missing static vars:

```bash
# ....Container identification (set by dna init)................................................
# Note: PLACEHOLDER_DN_PROJECT_IMAGE_NAME is automatically replaced by 'dna init'
DN_PROJECT_IMAGE_NAME=PLACEHOLDER_DN_PROJECT_IMAGE_NAME
```

Update `init.bash` to replace `PLACEHOLDER_DN_PROJECT_IMAGE_NAME` in HPC profile dotenv files
(same pattern as `PLACEHOLDER_DN_PROJECT_GIT_NAME` replacement).

**2.2 — `dna::get_apptainer_slurm_exec_flags` in `apptainer_tools.bash`**

Add `--cleanenv` after `--no-eval` (from Issue 1). The `--env-file` for the HPC profile is
already present. Only add `--env` for truly dynamic runtime variables:

```bash
  # Disable shell evaluation of environment variables (match Docker/OCI behavior)
  flags+=("    --no-eval \\")
  # Clean environment to prevent host env leakage (match Docker isolation behavior)
  flags+=("    --cleanenv \\")

  # GPU support — conditional on profile (from Issue 1)
  if [[ "${APPTAINER_ENABLE_GPU:-true}" == "true" ]]; then
      flags+=("    --nv \\")
  fi

  # Bind mounts (from docker-compose.run.slurm.yaml volumes, minus X11/display)
  flags+=("    --bind /etc/localtime:/etc/localtime:ro \\")
  # ... existing bind mounts unchanged ...

  # Environment file — passes all static config vars from HPC profile
  # (DN_PROJECT_USER, DN_HOST, IS_SLURM_RUN, DN_ENTRYPOINT_TRACE_EXECUTION, etc.)
  flags+=("    --env-file ${profile_env_file} \\")

  # Dynamic runtime env vars — Slurm-assigned, not known at config time
  # These MUST be passed via --env because they are set by the SLURM scheduler at job runtime
  flags+=("    --env CUDA_VISIBLE_DEVICES=\${CUDA_VISIBLE_DEVICES} \\")
  flags+=("    --env SLURM_JOB_ID=\${SLURM_JOB_ID} \\")
  flags+=("    --env SLURM_TMPDIR=\${SLURM_TMPDIR} \\")
  flags+=("    --env SLURM_JOB_NAME=\${SLURM_JOB_NAME} \\")
  flags+=("    --env SLURM_NODELIST=\${SLURM_NODELIST} \\")

  # Working directory (matches Dockerfile WORKDIR / entrypoint cd)
  flags+=("    --pwd ${dn_project_path}/src \\")
  # ... rest unchanged ...
```

**2.3 — All 4 slurm job templates**

Add `--cleanenv` and dynamic `--env` flags. The templates already `source` the HPC profile and
already have `--env-file`. Only add the dynamic Slurm vars:

```bash
apptainer exec \
    --no-eval \
    --cleanenv \
    ${NV_FLAG} \
    --bind /etc/localtime:/etc/localtime:ro \
    ... existing bind mounts ...
    --env-file "${PROFILE_ENV_FILE}" \
    --env CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES}" \
    --env SLURM_JOB_ID="${SLURM_JOB_ID}" \
    --env SLURM_TMPDIR="${SLURM_TMPDIR}" \
    --env SLURM_JOB_NAME="${SLURM_JOB_NAME}" \
    --env SLURM_NODELIST="${SLURM_NODELIST}" \
    ... rest unchanged ...
```

**Key advantage:** All static configuration changes are made in one place (the HPC profile
dotenv file) and automatically picked up by both `--env-file` in the `apptainer exec` command
and by DNA's build/save commands. No need to update `--env` flags when adding new config vars.

##### Testing

- `test_apptainer_tools.bats`: Assert `--cleanenv` is present and dynamic `--env` flags
  (`CUDA_VISIBLE_DEVICES`, `SLURM_JOB_ID`, `SLURM_TMPDIR`, `SLURM_JOB_NAME`,
  `SLURM_NODELIST`) are present in `dna::get_apptainer_slurm_exec_flags` output.
- `dryrun_apptainer_command_generation.bash`: Verify `--cleanenv` and dynamic `--env` flags
  appear in generated scripts and printed commands.
- `test_init.bats`: Assert `PLACEHOLDER_DN_PROJECT_IMAGE_NAME` is replaced in HPC profile
  dotenv files.

##### Documentation

- `apptainer.md`: Add `--cleanenv` explanation to the exec flags section. Document the
  two-tier strategy: static vars via `--env-file` (HPC profile), dynamic Slurm vars via
  `--env`. Explain rationale (prevent host env leakage, single source of truth for config).
- `run.md`: Add note in `--help-slurm-apptainer` section about `--cleanenv` behavior and
  the env-file approach.

---

#### Issue 3: Add `--no-home` Flag

**Problem:** Apptainer auto-mounts `$HOME` into the container by default. Python packages
installed with `pip install --user` on the HPC host (`~/.local/lib/python*/`) will be visible
inside the container's Python, causing version conflicts.

**Reference:** <https://apptainer.org/docs/user/latest/docker_and_oci.html> — "Differences and
Limitations vs Docker" section.

##### Implementation

**3.1 — `dna::get_apptainer_slurm_exec_flags` in `apptainer_tools.bash`**

Add `--no-home` after `--cleanenv` and before `--nv`:

```bash
  flags+=("    --cleanenv \\")
  # Prevent $HOME auto-mount (avoids pip --user package conflicts from host)
  flags+=("    --no-home \\")
  flags+=("    --nv \\")
```

**3.2 — All 4 slurm job templates**

Add `--no-home \` in the same position:

```bash
apptainer exec \
    --no-eval \
    --cleanenv \
    --no-home \
    --nv \
    ...
```

##### Testing

- `test_apptainer_tools.bats`: Assert `--no-home` is present in
  `dna::get_apptainer_slurm_exec_flags` output.
- `dryrun_apptainer_command_generation.bash`: Verify `--no-home` appears in generated
  scripts.

##### Documentation

- `apptainer.md`: Add `--no-home` to exec flags section with explanation about preventing
  `~/.local/lib/python*/` conflicts. Add a note that if users need `$HOME` access, they can
  add an explicit `--bind $HOME:$HOME` in the slurm job template's `job_setup_callback` or
  customize the `apptainer exec` command.

---

#### Issue 4: Enforce `APPTAINER_TARGET_PLATFORM` via HPC Profile

**Problem:** When `dna build slurm --apptainer` runs on Apple Silicon Macs, `docker compose
build` may produce an `arm64` image unless the platform is explicitly forced. The `save.bash`
metadata says `APPTAINER_TARGET_PLATFORM=linux/amd64` but the build doesn't enforce it.

**Solution:** Add `APPTAINER_TARGET_PLATFORM` to HPC profile dotenv files and use it in `build.bash`
and `save.bash` to set `DOCKER_DEFAULT_PLATFORM` before Docker build/save.

##### Implementation

**4.1 — HPC profile dotenv files**

Add `APPTAINER_TARGET_PLATFORM` to all 3 HPC profiles (already have `DN_HOST=linux/x86`):

```bash
# ....HPC runtime configuration....................................................................
# Target platform for Docker image build (linux/amd64 required for x86 HPC nodes)
# This is used to set DOCKER_DEFAULT_PLATFORM during 'dna build slurm --apptainer'
DN_HOST=linux/x86
APPTAINER_TARGET_PLATFORM=linux/amd64
```

**4.2 — `build.bash`**

After `dna::load_apptainer_profile_env`, export `DOCKER_DEFAULT_PLATFORM` from the profile's
`APPTAINER_TARGET_PLATFORM`:

```bash
# After dna::load_apptainer_profile_env call:
if [[ -n "${apptainer_profile}" ]]; then
    # Enforce target platform for cross-architecture build (e.g., arm64 Mac → amd64 HPC)
    export DOCKER_DEFAULT_PLATFORM="${APPTAINER_TARGET_PLATFORM:-linux/amd64}"
    n2st::print_msg "Enforcing build platform: ${DOCKER_DEFAULT_PLATFORM} (from profile: ${apptainer_profile})"
fi
```

**4.3 — `save.bash`**

Same pattern — enforce `DOCKER_DEFAULT_PLATFORM` before `docker image save`:

```bash
if [[ -n "${apptainer_profile}" ]]; then
    export DOCKER_DEFAULT_PLATFORM="${APPTAINER_TARGET_PLATFORM:-linux/amd64}"
    n2st::print_msg "Enforcing save platform: ${DOCKER_DEFAULT_PLATFORM}"
fi
```

Also update the metadata line to read from the variable instead of hardcoding:

```bash
# Current:
APPTAINER_TARGET_PLATFORM=linux/amd64

# After:
APPTAINER_TARGET_PLATFORM=${APPTAINER_TARGET_PLATFORM:-linux/amd64}
```

##### Testing

- `test_apptainer_tools.bats` or new test: Verify `APPTAINER_TARGET_PLATFORM` is sourced from
  profile and `DOCKER_DEFAULT_PLATFORM` is exported.
- `test_save_apptainer.bats`: Verify metadata contains `APPTAINER_TARGET_PLATFORM` matching
  profile value.
- `test_init.bats`: Verify `APPTAINER_TARGET_PLATFORM` is present in initialized HPC profile
  files.

##### Documentation

- `apptainer.md`: Add `APPTAINER_TARGET_PLATFORM` to the HPC profile configuration table with
  explanation that it enforces cross-architecture builds on Apple Silicon Macs.
- `save.md`: Note that platform is enforced from HPC profile.

---

#### Issue 5: Apptainer Minimum Version Warning

**Problem:** Several flags introduced by Issues 1–3 (`--no-eval`, `--cleanenv`) and
`--env-file` comment handling require Apptainer ≥1.1.

**Solution:** Add a simple warning message that prints the minimum compatible Apptainer version.
No version parsing or comparison logic — just a static informational echo.

##### Implementation

**5.1 — `dna::generate_apptainer_run_script` in `apptainer_tools.bash`**

Add a simple warning near the top of the generated script (after `set -e`):

```bash
set -e

# ====Apptainer compatibility======================================================================
echo "[info] This script requires Apptainer >= 1.1.0 (for --no-eval, --cleanenv, --env-file comment support)." 1>&2
```

**5.2 — `dna::generate_apptainer_build_sif_script` in `apptainer_tools.bash`**

Add the same warning line to the generated `build_sif.sh` script:

```bash
set -e

echo "[info] This script requires Apptainer >= 1.1.0." 1>&2
```

**5.3 — All 4 slurm job templates**

Add the same one-line warning before the `apptainer exec` command:

```bash
# ====Apptainer compatibility======================================================================
echo "[info] This script requires Apptainer >= 1.1.0 (for --no-eval, --cleanenv, --env-file comment support)." 1>&2
```

Files:
- `slurm_job.apptainer.valeria.template.bash`
- `slurm_job.apptainer.compute_canada.template.bash`
- `slurm_job.apptainer.mamba.template.bash`
- `slurm_job.apptainer.hpc_hydra.template.bash`

##### Testing

- `dryrun_apptainer_command_generation.bash`: Verify generated scripts contain the
  `Apptainer >= 1.1.0` warning string.
- No unit test for actual version checking (just a static informational message).

##### Documentation

- `apptainer.md`: Add a "Requirements" or "Prerequisites" section stating minimum Apptainer
  version ≥1.1.0 with explanation of which features require it (`--no-eval`, `--cleanenv`,
  `--env-file` comment handling).
- `run.md`: Add minimum version note in Apptainer/HPC section.
- HPC profile dotenv file headers: Add note about minimum Apptainer version.

---

#### Implementation Order

Recommended implementation sequence (dependencies flow top-down):

```
Issue 1 (--no-eval)          ← standalone, no dependencies
    ↓
Issue 3 (--no-home)          ← standalone, same pattern as Issue 1
    ↓
Issue 2 (--cleanenv + --env) ← depends on Issue 1 flag ordering; most complex
    ↓
Issue 4 (platform enforce)   ← independent but touches build/save paths
    ↓
Issue 5 (version warning)    ← depends on Issues 1–3 (references their flags)
    ↓
Final: documentation pass + test execution
```

#### Validation Checklist

- [ ] All 486+ bats tests pass (0 failures)
- [ ] All 8+ dry-run integration tests pass
- [ ] Generated `run_apptainer_*.sh` scripts contain all new flags
- [ ] Generated `build_sif.sh` contains minimum version warning
- [ ] All 4 slurm job templates contain all new flags
- [ ] HPC profile dotenv files contain `APPTAINER_TARGET_PLATFORM`
- [ ] `dna build slurm --apptainer` sets `DOCKER_DEFAULT_PLATFORM`
- [ ] Documentation updated: `apptainer.md`, `run.md`, `save.md`, `guidelines.dna.md`
