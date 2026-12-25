# DNA build modes

`develop` is the default for day-to-day work and is covered in `SKILL.md`. This file covers the
other modes.

| Mode | `src/` and `tests/` | Use |
|---|---|---|
| `develop` | Mounted read-write | Active development and debugging |
| `deploy` | Copied into the image at build time | Deployment on servers and embedded systems |
| `ci-tests` | Copied into the image at build time | Automated tests in continuous integration |
| `slurm` | Copied into the image at build time | SLURM jobs, see [slurm-apptainer.md](slurm-apptainer.md) |
| `release` | Copied into the image at build time | Release images; in development |

In every mode except `develop`, a code change needs a rebuild to reach the container.

## deploy

```bash
dna build deploy                       # build
dna build --push deploy                # build and push to Docker Hub (needs authentication)
dna build deploy --squash              # collapse the image layers into one
dna up --no-attach deploy              # start the deploy container in the background
dna exec deploy -- <command>           # run a command in it
dna run deploy -- <command>            # or run a command in a new container
dna down
```

- Pass `deploy` explicitly: `dna up`, `dna exec` and `dna attach` default to `develop`.
- In a project loaded with `dna load` from a deploy save, the deploy service is selected
  automatically. See [offline-save-load.md](offline-save-load.md).

## ci-tests

```bash
dna build ci-tests                     # required first
dna run ci-tests                       # run the container default command
dna run ci-tests <command> [args]      # or run a given command
```

- The container is not interactive and is removed when the command ends.
- Options: `-e`, `-w`, `-T`, `-v`.

## release

```bash
dna build release
```

Release mode is still in development. Check `dna build --help` and `dna config release` before
relying on it.

## Inspect a mode

```bash
dna config deploy [darwin|linux|jetson]    # merged compose configuration
dna config ci-tests
dna project validate                       # dry-run build and run of every service
```
