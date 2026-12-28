# Squashing Mechanism Refactoring Plan

**Date**: 2026-04-07  
**Status**: Implemented  
**Scope**: `dna::squash_docker_image` in `src/lib/core/utils/apptainer_tools.bash`

---

## Problem Statement

The current squashing mechanism uses `docker export | docker import`, which **collapses all layers into one** (desired) but **destroys all Docker image metadata** (undesired):

| Metadata lost by current implementation |
|------------------------------------------|
| `ENV` variables |
| `ENTRYPOINT` / `CMD` |
| `WORKDIR` |
| `LABEL` |
| `USER` |

This metadata is essential for DNA/DN container runtime correctness:
- `ENTRYPOINT`/`CMD` define the container startup behavior (`dn_entrypoint.init.bash`)
- `ENV` variables carry build-time configuration into the container
- `WORKDIR` sets the working directory for DNA entrypoints
- `LABEL` carries OCI metadata used by tooling and auditing
- `USER` determines the runtime user (critical for HPC/Apptainer UID matching)

The fix must preserve all of the above while still collapsing layer history.

---

## Proposed Solution: Metadata-Preserving Squash via `docker build --squash`-style Dockerfile

### Core Strategy

Replace the `docker export | docker import` pipeline with a two-step process:

1. **Inspect** the original image to extract all metadata (`ENV`, `ENTRYPOINT`, `CMD`, `WORKDIR`, `LABEL`, `USER`).
2. **Rebuild** a single-layer image using a minimal Dockerfile that:
   - Uses `FROM scratch`
   - Adds the exported filesystem as a single tar layer via `ADD`
   - Re-applies all extracted metadata via Dockerfile directives

This produces an image with:
- ✅ A single layer (squashed filesystem)
- ✅ All original metadata preserved
- ✅ No intermediate layer history

### Why not `docker build --squash`?

`docker build --squash` is an experimental BuildKit feature that is not consistently available and still requires a Dockerfile context. The `FROM scratch + ADD + metadata` approach is explicit, portable (macOS + Ubuntu), and gives full control over what is preserved.

### Why not `docker buildx imagetools`?

`docker buildx imagetools` can manipulate manifests but cannot merge/squash layers — it is for multi-platform manifest management, not layer reduction.

---

## Implementation Plan

### Step 1 — Refactor `dna::squash_docker_image` in `apptainer_tools.bash`

**File**: `src/lib/core/utils/apptainer_tools.bash`  
**Function**: `dna::squash_docker_image` (lines 775–813)

#### New algorithm

```
dna::squash_docker_image(image_name):
  1. docker inspect → extract: Env[], Entrypoint[], Cmd[], WorkingDir, Labels{}, User
  2. docker create <image_name> → container_id
  3. docker export <container_id> → filesystem.tar  (write to TMPDIR)
  4. Generate Dockerfile:
       FROM scratch
       ADD filesystem.tar /
       [ENV ...]       ← from step 1
       [LABEL ...]     ← from step 1
       [WORKDIR ...]   ← from step 1
       [USER ...]      ← from step 1
       [ENTRYPOINT ...]← from step 1
       [CMD ...]       ← from step 1
  5. docker build --no-cache -t <image_name>-squashed -f <Dockerfile> <build_context_dir>
  6. docker tag <image_name>-squashed <image_name>
  7. docker rmi <image_name>-squashed
  8. docker rm <container_id>
  9. rm -rf <TMPDIR>
```

#### Detailed implementation example

```bash
function dna::squash_docker_image() {
  local image_name="${1:?err}"
  local squashed_tag="${image_name}-squashed"
  local tmp_dir
  tmp_dir=$(mktemp -d)

  n2st::print_msg "Squashing Docker image: ${image_name}"
  n2st::print_msg "  Collapsing all layers into one while preserving metadata (ENV, ENTRYPOINT, CMD, WORKDIR, LABEL, USER)."

  # ....Step 1: Extract metadata from source image...........................................
  local env_vars entrypoint cmd workdir user labels_json
  env_vars=$(docker inspect --format='{{json .Config.Env}}' "${image_name}" 2>/dev/null) || {
    n2st::print_msg_error "Failed to inspect image: ${image_name}"
    rm -rf "${tmp_dir}"
    return 1
  }
  entrypoint=$(docker inspect --format='{{json .Config.Entrypoint}}' "${image_name}" 2>/dev/null)
  cmd=$(docker inspect --format='{{json .Config.Cmd}}' "${image_name}" 2>/dev/null)
  workdir=$(docker inspect --format='{{.Config.WorkingDir}}' "${image_name}" 2>/dev/null)
  user=$(docker inspect --format='{{.Config.User}}' "${image_name}" 2>/dev/null)
  labels_json=$(docker inspect --format='{{json .Config.Labels}}' "${image_name}" 2>/dev/null)

  # ....Step 2: Create temporary container and export filesystem.............................
  local container_id
  container_id=$(docker create "${image_name}") || {
    n2st::print_msg_error "Failed to create temporary container from: ${image_name}"
    rm -rf "${tmp_dir}"
    return 1
  }

  n2st::print_msg "  Exporting filesystem from container ${container_id}..."
  docker export "${container_id}" > "${tmp_dir}/filesystem.tar" || {
    docker rm "${container_id}" 2>/dev/null || true
    rm -rf "${tmp_dir}"
    n2st::print_msg_error "Failed to export container filesystem"
    return 1
  }

  docker rm "${container_id}" || {
    n2st::print_msg_warning "Failed to remove temporary container: ${container_id}"
  }

  # ....Step 3: Build Dockerfile with preserved metadata.....................................
  local dockerfile="${tmp_dir}/Dockerfile"
  {
    echo "FROM scratch"
    echo "ADD filesystem.tar /"

    # ENV variables (JSON array → Dockerfile ENV directives)
    # env_vars is a JSON array like: ["VAR1=val1","VAR2=val2"]
    if [[ "${env_vars}" != "null" && -n "${env_vars}" ]]; then
      # Parse JSON array into individual ENV lines using python (cross-platform)
      # Falls back to a sed-based approach if python is unavailable
      if command -v python3 &>/dev/null; then
        python3 -c "
import json, sys
envs = json.loads(sys.argv[1])
for e in envs:
    k, _, v = e.partition('=')
    # Escape double quotes in value
    v_escaped = v.replace('\"', '\\\\\"')
    print(f'ENV {k}=\"{v_escaped}\"')
" "${env_vars}"
      else
        # Fallback: emit as a single ENV directive with space-separated key=value pairs
        # Works for simple values without spaces; complex values require python3
        local env_line
        env_line=$(echo "${env_vars}" | tr -d '[]"' | tr ',' ' ')
        echo "ENV ${env_line}"
      fi
    fi

    # LABEL (JSON object → Dockerfile LABEL directive)
    if [[ "${labels_json}" != "null" && -n "${labels_json}" && "${labels_json}" != "{}" ]]; then
      if command -v python3 &>/dev/null; then
        python3 -c "
import json, sys
labels = json.loads(sys.argv[1])
if labels:
    pairs = ' '.join(f'{k}=\"{v}\"' for k, v in labels.items())
    print(f'LABEL {pairs}')
" "${labels_json}"
      fi
    fi

    # WORKDIR
    if [[ -n "${workdir}" ]]; then
      echo "WORKDIR ${workdir}"
    fi

    # USER
    if [[ -n "${user}" ]]; then
      echo "USER ${user}"
    fi

    # ENTRYPOINT (JSON array → Dockerfile ENTRYPOINT directive)
    if [[ "${entrypoint}" != "null" && -n "${entrypoint}" ]]; then
      echo "ENTRYPOINT ${entrypoint}"
    fi

    # CMD (JSON array → Dockerfile CMD directive)
    if [[ "${cmd}" != "null" && -n "${cmd}" ]]; then
      echo "CMD ${cmd}"
    fi

  } > "${dockerfile}"

  n2st::print_msg "  Building squashed image from single-layer filesystem + preserved metadata..."
  if [[ "${DNA_DEBUG:-false}" == true ]]; then
    n2st::print_msg "  Generated Dockerfile:"
    cat "${dockerfile}" | sed 's/^/    /'
  fi

  # ....Step 4: Build the squashed image.....................................................
  docker build --no-cache -t "${squashed_tag}" -f "${dockerfile}" "${tmp_dir}" || {
    rm -rf "${tmp_dir}"
    n2st::print_msg_error "Failed to build squashed image: ${squashed_tag}"
    return 1
  }

  # ....Step 5: Re-tag squashed image to replace the original................................
  docker tag "${squashed_tag}" "${image_name}" || {
    rm -rf "${tmp_dir}"
    n2st::print_msg_error "Failed to re-tag squashed image to: ${image_name}"
    return 1
  }

  docker rmi "${squashed_tag}" 2>/dev/null || true
  rm -rf "${tmp_dir}"

  n2st::print_msg_done "Image squashed successfully: ${image_name}"
  return 0
}
```

#### Key design decisions

| Decision | Rationale |
|----------|-----------|
| Use `python3` for JSON parsing | Avoids `jq` dependency; `python3` is available on both macOS and Ubuntu. Fallback provided for ENV if python3 absent. |
| `FROM scratch + ADD filesystem.tar /` | Standard Docker single-layer pattern; portable across all Docker versions |
| `docker build --no-cache` | Ensures the single-layer image is built fresh without BuildKit cache interference |
| Write `filesystem.tar` to `tmp_dir` (not piped) | Avoids pipe failure race condition; enables reliable `ADD` in Dockerfile |
| Conditional `ENTRYPOINT`/`CMD` (skip `null`) | `docker inspect` returns JSON `null` when not set; skip to avoid invalid Dockerfile |
| Debug output of Dockerfile via `DNA_DEBUG` | Follows existing DNA debug pattern |

---

### Step 2 — Update documentation strings inside `apptainer_tools.bash`

Update the `dna::squash_docker_image` function header comment to:
- Remove "loses image history and metadata" from the description
- Replace with "preserves `ENV`, `ENTRYPOINT`/`CMD`, `WORKDIR`, `LABEL`, `USER`; removes intermediate layers"
- Document the `python3` dependency for JSON parsing

---

### Step 3 — Update `--squash` option documentation in `build.bash` and `save.bash`

**Files**: `src/lib/commands/build.bash`, `src/lib/commands/save.bash`

In `DOCUMENTATION_BUFFER_BUILD` and `DOCUMENTATION_BUFFER_SAVE`, update the `--squash` description:

**Before**:
```
Uses docker export/import method (loses image history and metadata).
```

**After**:
```
Uses docker export/import + rebuild method. Collapses all layers into one.
Preserves ENV, ENTRYPOINT/CMD, WORKDIR, LABEL, USER.
Deletes intermediate layer history. Requires python3 on host for JSON metadata parsing.
```

---

### Step 4 — Update markdown documentation

**Files**:
- `documentation/command/build.md` — Update `--squash` option description table row
- `documentation/command/save.md` (if exists) — Same

**Change**: Replace "loses image history and metadata" with "preserves image metadata (ENV, ENTRYPOINT, CMD, WORKDIR, LABEL, USER); removes layer history".

---

### Step 5 — Update bats unit tests in `test_apptainer_tools.bats`

**File**: `tests/tests_bats/test_apptainer_tools.bats`

#### Tests to update

The existing tests mock `docker` commands for the old `export | import | tag` pipeline. They need to be updated to mock the new pipeline: `inspect`, `create`, `export`, `build`, `tag`, `rmi`, `rm`.

#### New test cases to add

1. **`dna::squash_docker_image` with valid image → metadata preserved in generated Dockerfile**
   - Mock `docker inspect` to return known ENV/ENTRYPOINT/CMD/WORKDIR/USER/LABEL values
   - Mock `docker export` to write a dummy tar to stdout
   - Mock `docker build` to capture the Dockerfile path and verify its content
   - Assert the generated Dockerfile contains the expected `ENV`, `ENTRYPOINT`, `CMD`, `WORKDIR`, `USER`, `LABEL` lines

2. **`dna::squash_docker_image` → null ENTRYPOINT/CMD are skipped**
   - Mock `docker inspect` to return `null` for Entrypoint and Cmd
   - Assert the generated Dockerfile does NOT contain `ENTRYPOINT` or `CMD` lines

3. **`dna::squash_docker_image` → null/empty LABEL is skipped**
   - Mock `docker inspect` to return `{}` for Labels
   - Assert the generated Dockerfile does NOT contain `LABEL` lines

4. **`dna::squash_docker_image` → docker inspect failure causes error**
   - Mock `docker inspect` to return exit code 1
   - Assert function returns error with appropriate message

5. **`dna::squash_docker_image` → docker build failure causes error and cleans up tmp**
   - Mock `docker build` to return exit code 1
   - Assert function returns error and tmp directory is removed

#### Test mock pattern for new pipeline

```bash
@test "dna::squash_docker_image with valid image › metadata preserved in Dockerfile" {
  run bash -c "
    source \${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='\${MOCK_PROJECT_ROOT}'

    function docker() {
      case \"\$1\" in
        inspect)
          case \"\$2\" in
            --format=*Env*)      echo '[\"ROS_DISTRO=humble\",\"WORKDIR=/app\"]' ;;
            --format=*Entrypoint*) echo '[\"/entrypoints/dn_entrypoint.init.bash\"]' ;;
            --format=*Cmd*)      echo '[\"/bin/bash\"]' ;;
            --format=*WorkingDir*) echo '/dockerized-norlab/project/src' ;;
            --format=*User*)     echo 'ros' ;;
            --format=*Labels*)   echo '{\"org.opencontainers.image.authors\":\"test\"}' ;;
            *) echo 'mock-inspect' ;;
          esac
          return 0 ;;
        create) echo 'mock-container-id'; return 0 ;;
        export) dd if=/dev/zero bs=1 count=1 2>/dev/null; return 0 ;;
        build)  echo 'Mock docker build success'; return 0 ;;
        tag)    echo 'Mock docker tag'; return 0 ;;
        rm|rmi) return 0 ;;
        *) echo \"Mock docker: \$*\"; return 0 ;;
      esac
    }
    export -f docker

    source \${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_success
  assert_output --partial 'squashed successfully'
}
```

---

### Step 6 — Add integration/dry-run test (optional, in `tests_dryrun_and_tests_scripts/`)

A dry-run test that:
- Builds a minimal test Docker image with known metadata
- Calls `dna::squash_docker_image` against it (requires Docker available)
- Runs `docker inspect` on the result and verifies all metadata is identical

This is tagged as a **long test** and goes in `tests/tests_dryrun_and_tests_scripts_long_tests/`.

---

## Summary of files to change

| File | Change type | Description |
|------|-------------|-------------|
| `src/lib/core/utils/apptainer_tools.bash` | **Refactor** | Replace `docker export/import` with `inspect + export + Dockerfile build` pipeline |
| `src/lib/commands/build.bash` | **Doc update** | Update `--squash` description in `DOCUMENTATION_BUFFER_BUILD` |
| `src/lib/commands/save.bash` | **Doc update** | Update `--squash` description in `DOCUMENTATION_BUFFER_SAVE` |
| `documentation/command/build.md` | **Doc update** | Update `--squash` row in options table |
| `tests/tests_bats/test_apptainer_tools.bats` | **Test update + new tests** | Update existing mocks, add metadata-preservation tests |

---

## Prerequisites and constraints

| Constraint | Notes |
|------------|-------|
| `python3` must be available on host | Used for JSON parsing of `docker inspect` output. Present by default on macOS 12+ and Ubuntu 20.04+. If absent, ENV fallback path handles simple cases. |
| `docker build` must be available | Same requirement as existing `docker` commands in the function. |
| `FROM scratch` requires Docker >= 1.5 | Safe assumption; DNA targets current Docker versions. |
| `ADD <tar> /` extracts tar at build time | Standard Docker behavior; no external dependencies. |
| Cross-platform: macOS + Ubuntu | All commands used are available on both platforms. |
| Apptainer compatibility | The squashed image produced is a valid OCI image; Apptainer's `docker-archive:` and `docker://` paths handle it identically to multi-layer images. |

---

## Metadata preservation: before/after comparison

| Metadata | Current (export/import) | Proposed (inspect+rebuild) |
|----------|------------------------|---------------------------|
| `ENV` | ❌ Lost | ✅ Preserved |
| `ENTRYPOINT` | ❌ Lost | ✅ Preserved |
| `CMD` | ❌ Lost | ✅ Preserved |
| `WORKDIR` | ❌ Lost | ✅ Preserved |
| `LABEL` | ❌ Lost | ✅ Preserved |
| `USER` | ❌ Lost | ✅ Preserved |
| Layer history | ✅ Removed | ✅ Removed |
| Filesystem content | ✅ Preserved | ✅ Preserved |

---

## Open questions for AI operator review

1. **`python3` dependency**: Is it acceptable to require `python3` on the host for JSON parsing, or should we use a pure-bash JSON parser instead?
2. **ENV with spaces/special characters**: The `python3` path handles complex ENV values safely. The fallback (no python3) only handles simple `KEY=value` pairs without spaces. Is the fallback sufficient or should we make `python3` mandatory?
3. **Integration test scope**: Should the integration/dry-run test be included in the immediate implementation or deferred?
4. **`docker buildx build` vs `docker build`**: Should we use `docker buildx build` for consistency with the rest of the DNA build pipeline, or keep plain `docker build` for simplicity?
