# Review: DNA Apptainer Code vs Apptainer Documentation

After reviewing all Apptainer-related DNA code against the official Apptainer documentation at
[docker_and_oci.html](https://apptainer.org/docs/user/latest/docker_and_oci.html) and
[gpu.html](https://apptainer.org/docs/user/latest/gpu.html), here is the full assessment.

---

## What Works Correctly

### GPU Support (`--nv` flag) ✅
The `--nv` flag in `dna::get_apptainer_slurm_exec_flags` and all 3 slurm job templates is the correct Apptainer equivalent of Docker's `runtime: nvidia`. Per the Apptainer GPU docs, `--nv` bind-mounts host NVIDIA driver libraries and device files into the container and sets `LD_LIBRARY_PATH` — no Docker daemon or `nvidia-container-runtime` needed. This is the standard approach.

### Read-Only SIF Handling (`--writable-tmpfs`) ✅
All generated `apptainer exec` commands include `--writable-tmpfs`, which is correct. Per the docs, SIF is read-only (SquashFS), and `--writable-tmpfs` creates a temporary overlay for writes that is discarded on exit. This is needed for numba cache (`/tmp/numba_cache`) and any other temp writes. The entrypoint's `pyclean` graceful handling (`2>/dev/null || true`) is also correct since byte-compiled files in the read-only SIF cannot be removed.

### `apptainer exec` vs `apptainer run` ✅
DNA correctly uses `apptainer exec` with an explicit entrypoint path (`/dockerized-norlab/project/project-slurm/dn_entrypoint.init.bash`) rather than `apptainer run`. Per the docs, `apptainer exec` "mirrors Docker/OCI runtimes" for argument handling without runscript evaluation issues. This is the right choice since the Docker image has a defined `ENTRYPOINT` that Apptainer would otherwise handle differently with `run`.

### `docker-archive:` SIF Build ✅
The `build_sif.sh` helper correctly uses `apptainer build <name>.sif docker-archive:<name>.tar` which is the documented way to convert Docker tar archives to SIF format.

### Entrypoint Apptainer Detection ✅
The entrypoint checks for `APPTAINER_CONTAINER` (≥1.0) and `SINGULARITY_CONTAINER` (legacy), which are environment variables that Apptainer automatically sets inside the container. This is correct.

### `runtime` Field in `docker-compose.run.slurm.yaml` ✅
Only used by the Docker-based slurm path (Mamba). The Apptainer path completely bypasses docker-compose. Comment is accurate.

### DN_PROJECT_USER Baked Into Image ✅
Apptainer ignores the Dockerfile `USER` directive — it runs as the host user. However, DNA correctly bakes `DN_PROJECT_USER` from the HPC profile at Docker build time, which sets file ownership inside the image. Since Apptainer maps host UID/GID, the files will be owned by the correct user if `DN_PROJECT_USER` matches the HPC login name. This is the right approach.

### Namespace Handling ✅
The `.env.valeria` and `.env.compute_canada` correctly note that "Apptainer automatically uses host network, PID, and IPC namespaces (no flags needed)." Per the Apptainer docs, Apptainer favors integration over isolation and shares these namespaces by default — matching Docker's `network_mode: host`, `pid: host`, `ipc: host` in the compose file without needing explicit flags.

---

## Potential Issues & Recommendations

### Issue 1: Missing `--no-eval` Flag ⚠️ (Medium Risk)

**What:** Per the Apptainer docs, Apptainer uses a shell interpreter to process environment variables on container startup, which **evaluates** them. Any `ENV` value in the Dockerfile containing shell metacharacters like `$(...)`, backticks, or `$VAR` references will be re-evaluated at runtime.

**Impact:** If any Docker `ENV` value contains `$(command)` syntax, it would be executed inside the container. Current DNA ENV values appear to be simple strings, but this is a latent risk for user-defined env vars or future changes.

**Recommendation:** Add `--no-eval` flag to the `apptainer exec` command in `dna::get_apptainer_slurm_exec_flags` and all 3 slurm job templates. This makes environment variable handling match Docker/OCI behavior exactly.

```bash
flags+=("    --no-eval \\")
```

### Issue 2: Missing `--cleanenv` Flag ⚠️ (Medium Risk)

**What:** Per the Apptainer docs, Apptainer propagates **most host environment variables** into the container by default. Docker does **not** propagate any host env vars. This means variables set in the user's HPC shell (e.g., `PYTHONPATH`, `LD_LIBRARY_PATH`, custom vars) will leak into the container and potentially override Docker `ENV` values.

**Impact:** A user's HPC `~/.bashrc` or module system could set `PYTHONPATH`, `CUDA_HOME`, or other variables that conflict with the container's carefully configured environment. This is a common source of subtle bugs on HPC clusters.

**Recommendation:** Consider adding `--cleanenv` flag. However, this is a **trade-off**: with `--cleanenv`, only `APPTAINERENV_*` prefixed variables and `--env`/`--env-file` vars are passed in. The `--env-file` with the HPC profile would still work, but Slurm-set variables like `CUDA_VISIBLE_DEVICES`, `SLURM_JOB_ID`, `SLURM_TMPDIR` would be blocked.

**Practical approach:** If `--cleanenv` is too restrictive, explicitly pass needed Slurm vars:
```bash
--cleanenv \
--env CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES}" \
--env SLURM_JOB_ID="${SLURM_JOB_ID}" \
--env SLURM_TMPDIR="${SLURM_TMPDIR}" \
```

Or document the risk and let users add `--cleanenv` themselves if they encounter conflicts.

### Issue 3: `$HOME` Auto-Mount ⚠️ (Low-Medium Risk)

**What:** Per the Apptainer docs, a default installation auto-mounts `$HOME`, `/tmp`, and the current working directory into the container. This means the user's HPC home directory content (including `~/.local/lib/python*/`, `~/.cache/`, etc.) is visible inside the container.

**Impact:** Python packages installed with `pip install --user` on the HPC host could be found by the container's Python, causing version conflicts. This is explicitly called out in the Apptainer docs as a common problem with Docker containers.

**Recommendation:** Consider adding `--contain` or `--no-home` flag if `$HOME` mount causes issues. The `--contain` flag prevents automatic mounts (you'd then need explicit `--bind` for everything). Since the templates already have explicit `--bind` mounts for all needed directories, adding `--no-home` would be the safer option:
```bash
flags+=("    --no-home \\")
```

### Issue 4: No Explicit `--platform linux/amd64` on Docker Build ℹ️ (Low Risk, Informational)

**What:** When `dna build slurm --apptainer` is used, the Docker build goes through `docker compose build` without forcing `--platform linux/amd64`. On Apple Silicon Macs, this could produce an `arm64` image unless the user has configured their builder appropriately.

**Impact:** The resulting tar archive would contain an arm64 image that won't run on x86_64 HPC nodes. The `save.bash` metadata says `APPTAINER_TARGET_PLATFORM=linux/amd64` but doesn't enforce it.

**Note:** This may already be handled by the existing multiarch builder configuration or compose file settings (the `DN_HOST` is set to `linux/x86` in both profiles). Worth verifying the actual build path ensures the correct architecture.

### Issue 5: `--env-file` Format Compatibility ℹ️ (Low Risk, Informational)

**What:** The HPC profile dotenv files (`.env.valeria`, `.env.compute_canada`) contain bash-style comments (`#`). Apptainer's `--env-file` flag expects a simple `KEY=VALUE` format. Per Apptainer docs, comment handling in `--env-file` may vary by version.

**Impact:** Older Apptainer versions might not handle comments gracefully in `--env-file`. Current versions (≥1.1) should be fine, but it's worth noting.

**Recommendation:** Either strip comments from the env file before passing to `--env-file`, or document the minimum Apptainer version requirement.

---

## Summary Table

| Aspect | Status | Notes |
|---|---|---|
| GPU (`--nv`) | ✅ Correct | Matches Apptainer docs exactly |
| Read-only SIF (`--writable-tmpfs`) | ✅ Correct | Needed for numba cache, temp writes |
| `apptainer exec` (not `run`) | ✅ Correct | Avoids runscript evaluation issues |
| `docker-archive:` SIF build | ✅ Correct | Standard conversion path |
| Entrypoint detection | ✅ Correct | `APPTAINER_CONTAINER` / `SINGULARITY_CONTAINER` |
| `runtime` field isolation | ✅ Correct | Only Docker path uses it |
| DN_PROJECT_USER / file ownership | ✅ Correct | Baked at build time, maps to host UID |
| Namespace sharing | ✅ Correct | Apptainer defaults match Docker compose flags |
| Environment evaluation (`--no-eval`) | ⚠️ Missing | Host shell evaluates ENV values — add `--no-eval` |
| Host env leakage (`--cleanenv`) | ⚠️ Missing | Host vars override Docker ENV — consider `--cleanenv` |
| `$HOME` auto-mount | ⚠️ Not addressed | User packages could conflict — consider `--no-home` |
| Build platform enforcement | ℹ️ Informational | No explicit `--platform linux/amd64` on build |
| `--env-file` comment handling | ℹ️ Informational | HPC profiles contain `#` comments |

## Verdict

The core pipeline logic (build → save tar → transfer → build SIF → exec) is **sound and correct**. The `apptainer exec` command structure, GPU support, SIF handling, bind mounts, and entrypoint logic all align with the Apptainer documentation.

The main recommendations are:
1. **Add `--no-eval`** — low effort, eliminates environment variable evaluation risk
2. **Consider `--cleanenv` + explicit Slurm var passthrough** — medium effort, eliminates host env contamination
3. **Consider `--no-home`** — low effort, prevents Python package conflicts from user's home directory
