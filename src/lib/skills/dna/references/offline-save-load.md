# Offline use: save and load

`dna save` writes a built image to a directory on a connected host. `dna load` restores it on a
host without internet.

## Save (connected host)

`dna save [OPTIONS] DIRPATH SERVICE`

```bash
dna build develop
dna save /path/to/transfer develop

dna build deploy
dna save /path/to/transfer deploy
```

- SERVICE: `develop`, `deploy` or `slurm`.
- The image must be built first. `dna build --save DIRPATH <service>` builds and saves in one
  step.
- Output: `DIRPATH/dna-save-<SERVICE>-<REPO_NAME>-<timestamp>/`.
- `deploy`: the archive holds the image and the full project structure, so it is
  self-contained.
- `develop`: the archive holds the image only. The project must be cloned on the target host.
- `slurm`: saves a tar archive; add `--apptainer <profile>` for the HPC converter script. See
  [slurm-apptainer.md](slurm-apptainer.md).
- `--squash` collapses the image layers before saving to reduce the archive size. It needs
  `python3` on the host.

## Transfer

Copy the `dna-save-...` directory to the target host (USB drive, `scp`, `rsync`). The target host
needs Docker and DNA installed.

## Load (offline host)

`dna load [OPTIONS] [SAVE_DIR_PATH]`

```bash
dna load /path/to/dna-save-deploy-<REPO_NAME>-<timestamp>

# or from inside the save directory
cd /path/to/dna-save-deploy-<REPO_NAME>-<timestamp> && dna load
```

- Metadata and archive integrity are validated before loading.
- `deploy`: `dna load` changes to the loaded project directory. Run later `dna` commands from
  that directory.
- `develop`: `dna load` runs the `dna-<DN_PROJECT_ALIAS_PREFIX>-cd` alias, which changes to the
  cloned project.

## After loading

```bash
dna up --no-attach
dna exec -- <command>
dna down
```

In a project loaded from a deploy save, `dna up`, `dna exec` and `dna run` select the deploy
service automatically when no service is given.

## Offline limits

- Works offline: `dna init`, builds from images already in the local image store, container
  start and stop, configuration commands.
- Needs internet: pulling base images, package installation during a build, `--push`,
  `--online-build`, `dna update`.
- Offline, `dna` prints a warning and skips the auto-update.
