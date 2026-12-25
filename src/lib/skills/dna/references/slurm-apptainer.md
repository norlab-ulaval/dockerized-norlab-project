# SLURM and Apptainer

Two ways to run a SLURM job, depending on the runtime of the server:

| Server runtime | DNA on the server | Path |
|---|---|---|
| Docker | Yes | `dna run slurm`, called from a SLURM launch script |
| Apptainer (HPC) | No | Build locally, transfer, run generated standalone scripts |

## Contents

- [Docker runtime: dna run slurm](#docker-runtime-dna-run-slurm)
- [Apptainer runtime](#apptainer-runtime)
- [Apptainer steps](#apptainer-steps)
- [Apptainer options](#apptainer-options)

## Docker runtime: dna run slurm

`dna run [OPTIONS] slurm <sjob-id> [--] <any-python-args>`

```bash
dna build slurm
dna run slurm NMO-001 -- launcher/train.py --epochs=10
dna down --slurm                       # stop the project slurm containers
```

- `<sjob-id>` is required. It identifies the container and the SLURM job.
- The slurm images are rebuilt automatically, unless `--skip-core-force-rebuild` or
  `--skip-slurm-force-rebuild` is given.
- The container stops when `scancel` is issued.
- On the server, call `dna run slurm ...` from a launch script submitted with `sbatch`. Examples
  are in `slurm_jobs/` (`slurm_job.*.dna.bash`, `slurm_job.dryrun.dna.bash`).

| Option | Effect |
|---|---|
| `--log-name <name>` | Log file name without postfix |
| `--log-path <path>` | Absolute path to the slurm log directory; created if missing |
| `--skip-core-force-rebuild` | Do not rebuild the core image |
| `--skip-slurm-force-rebuild` | Do not rebuild the slurm image |
| `--hydra-dry-run` | Dry-run the job with the registered hydra flag |
| `--register-hydra-dry-run-flag` | Hydra flag used by `--hydra-dry-run` |
| `-e`, `-w`, `-T`, `-v` | Same as `dna run develop` |

Validate the slurm configuration without running a job:

```bash
dna project validate --slurm                 # job scripts in slurm_jobs/
dna project validate --slurm "path/to/jobs"
```

## Apptainer runtime

- Apptainer is Linux-only. DNA never executes `apptainer` locally, so every `dna` step below
  works on macOS.
- DNA builds the slurm image for `linux/amd64` and generates standalone scripts. The server
  needs Apptainer 1.1.0 or newer and no DNA installation.
- `<profile>` selects a server dotenv file
  `.dockerized_norlab/configuration/hpc_server_profile/.env.<profile>`. Profiles shipped with
  `dna init`: `valeria`, `compute_canada`, `mamba`.
- There is no `dna apptainer` command. The workflow uses `--apptainer <profile>` on `dna build`
  and `dna save`, and `--generate-apptainer <profile>` (`--ga`) on `dna run slurm`.

## Apptainer steps

1. Local, build and choose a pipeline:

    ```bash
    dna build slurm --apptainer valeria --save   # tar archive + dna_tar_to_apptainer_sif_converter.sh
    dna build slurm --apptainer valeria --push   # registry push + dna_registry_to_apptainer_sif_converter.sh
    ```

   Both generate `dna_hpc_server_config.bash`. `--push` needs Docker Hub authentication.

2. Local, prepare the job, one of:

    - Copy `slurm_jobs/template/slurm_job.DNA_SJOB_NAME.apptainer.<profile>.bash` to
      `slurm_jobs/slurm_job.<name>.apptainer.<profile>.bash` and set `DNA_SJOB_NAME`,
      `python_arguments` and the optional callbacks.
    - Generate a run script with the python arguments baked in:

        ```bash
        dna run slurm NMO-001 --ga valeria -- launcher/train.py --epochs=10
        ```

      It writes `artifact/apptainer/run_apptainer_<sjob-id>.sh` and executes nothing.

3. Transfer to the server: `artifact/apptainer/`, the job script, `.dockerized_norlab/`,
   `data/external_data/` and `data/repository_data/`. The transfer and the next step happen on
   the server; give the user the commands instead of running them.

4. On the server, from the project root:

    ```bash
    bash artifact/apptainer/dna_hpc_server_config.bash                    # first time only
    bash artifact/apptainer/dna_tar_to_apptainer_sif_converter.sh         # --save pipeline
    bash artifact/apptainer/dna_registry_to_apptainer_sif_converter.sh    # --push pipeline
    sbatch slurm_jobs/slurm_job.<name>.apptainer.<profile>.bash           # job script
    bash artifact/apptainer/run_apptainer_<sjob-id>.sh                    # or generated run script
    ```

   `dna_hpc_server_config.bash` asks for a Docker Hub username and password.

## Apptainer options

`dna run slurm <sjob-id> --generate-apptainer <profile> [OPTIONS] [--] <python-args>`

| Option | Effect |
|---|---|
| `--sif-path <path>` | Path to the SIF file on the server (default `${SCRATCH}/sif/<image>-slurm-<target>.sif`) |
| `--output-dir <path>` | Directory for generated scripts |
| `--print-only` | Print the `apptainer exec` command, write no file |
| `--log-name <name>` | Log file name |

`dna build slurm --apptainer <profile>`:

| Option | Effect |
|---|---|
| `--save` | Tar archive pipeline |
| `--push` | Registry pipeline |
| `--squash` | Squash the slurm image before saving |
| `--gs-only` | Regenerate the converter script only, no build, no internet needed |

`dna save --apptainer <profile> DIRPATH slurm` saves the tar archive and the Apptainer artifacts
of an image that is already built.

More detail: `dna run --help-slurm-apptainer`.
