# Remote development

Use this when the code is edited on a local machine and the DNA container runs on a remote host
(a server or an embedded computer), with the project synchronized by `rsync` or an IDE
deployment.

Every `dna` command is the same as locally. It is wrapped in an `ssh` call that first moves to
the super project root on the remote host.

## Wrapper

```bash
ssh -t <remote-host> 'bash -i -c "dna-<prefix>-cd && dna <DNA-COMMAND> [OPTIONS]"'
```

- `<remote-host>`: the `ssh` host name or alias of the remote host. Ask the user for it when it
  is unknown.
- `dna-<prefix>-cd`: a shell alias on the remote host that changes to the super project root.
  `<prefix>` is the value of `DN_PROJECT_ALIAS_PREFIX` in
  `.dockerized_norlab/configuration/.env.dna`.
- `bash -i -c`: loads the interactive rc file of the remote user, where the alias is defined.
- `ssh -t`: requests a pseudo-TTY. Without a local terminal, `ssh` prints a warning that none
  will be allocated and continues; the warning can be ignored.

If the alias is missing, use the path instead:

```bash
ssh <remote-host> 'cd /path/to/super-project && dna <DNA-COMMAND> [OPTIONS]'
```

## Examples

```bash
# Start the develop container on the remote host
ssh -t <remote-host> 'bash -i -c "dna-<prefix>-cd && dna up --no-attach"'

# Run the tests in the remote container
ssh -t <remote-host> 'bash -i -c "dna-<prefix>-cd && dna exec -- bash -c '\''cd \$DN_PROJECT_PATH/src && python -m pytest --rootdir \$DN_PROJECT_PATH/tests \$DN_PROJECT_PATH/tests'\'' "'

# Same, with the working directory option instead of cd
ssh -t <remote-host> 'bash -i -c "dna-<prefix>-cd && dna exec -w /path/in/container -- python -m pytest"'

# Stop it
ssh -t <remote-host> 'bash -i -c "dna-<prefix>-cd && dna down"'
```

## Rules

- The non-interactive rules still apply: `dna up --no-attach`, never `dna attach` or a bare
  `dna exec`.
- Escape `$` as `\$` for a variable that must expand in the container, such as
  `\$DN_PROJECT_PATH`. Inside the double-quoted `bash -i -c "..."`, an unescaped `$` expands in
  the remote shell before the container sees it.
- Prefer `dna exec -w <container-path> -- <command>` over `bash -c 'cd ... && ...'`: it removes
  one level of quoting.
- The remote container sees the remote copy of the code. Synchronize local edits to the remote
  host before running. `data/shared_data/` is local to each host and is not synchronized.
