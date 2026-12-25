# dna skills

Install the DNA agent skill for AI coding agents.

## Synopsis

```bash
dna skills [OPTIONS]
```

## Description

The `dna skills` command installs the `dna` [agent skill](../ai_agent_skill.md) where AI coding agents look for skills. The skill teaches an agent how to use the `dna` command line in your project: how to build, start and stop the container, and how to run code and tests inside it instead of on the host.

The skill is copied from the DNA installation (`src/lib/skills/dna/`) into a `dna/` directory of the selected skills directory. Running the command again updates the installed skill in place. Only the `dna` skill directory is touched; other skills in the same directory are left alone.

## Options

| Option | Description |
|--------|-------------|
| `--install-level=<level>` | Where to install a preset destination: `repo` (the repository in the current directory) or `global` (your home directory). Default: `repo` |
| `--destination=<dest>` | A preset skills directory, `agents`, `claude` or `junie`, or a path to a skills directory. Default: `agents` |
| `--help`, `-h` | Show help message and exit |

Both `--option=value` and `--option value` forms are accepted.

### Destination

The `--destination` value is either a preset name or a path:

| Value | Read as |
|-------|---------|
| `agents`, `claude` or `junie` | A preset, placed according to `--install-level` |
| A value containing a `/`, or `.`, `..` or `~` | A path to a skills directory |
| Anything else, e.g., `claud` or `skills` | An error, so that a mistyped preset never becomes a directory |

When the destination is a path:

- The skill is installed in `<path>/dna/`. The path is the skills directory, not the skill directory: a path ending with `dna` gives `dna/dna/`.
- A relative path is resolved against the current directory, and missing directories are created.
- A leading `~` is expanded by the command, since the shell does not expand it in `--destination=~/dir`.
- It cannot be combined with `--install-level`.
- The current directory does not need to be a git repository.
- A directory of the current directory named like a preset is written with a leading `./`, e.g., `--destination=./agents`.

## Install Path

| Level | `agents` | `claude` | `junie` |
|-------|----------|----------|---------|
| `repo` | `./.agents/skills/dna/` | `./.claude/skills/dna/` | `./.junie/skills/dna/` |
| `global` | `~/.agents/skills/dna/` | `~/.claude/skills/dna/` | `~/.junie/skills/dna/` |

With `--destination=<path>`, the install path is `<path>/dna/`.

See the [AI agent skill guide](../ai_agent_skill.md#which-agent-reads-which-directory) to know which agent reads which directory.

## Requirements

- The `repo` level must be executed at the root of a git repository. The repository does not need to be DNA-initialized.
- `rsync` must be installed, as for the other DNA commands.

## Examples

### Install In The Current Repository

```bash
# Install in ./.agents/skills/dna/, the directory shared by Junie and Air in JetBrains IDEs
cd /path/to/your/project
dna skills
```

### Install For Claude Code

```bash
# Install in ./.claude/skills/dna/
dna skills --destination=claude

# Install in ~/.claude/skills/dna/, for all your projects
dna skills --install-level=global --destination=claude
```

### Install For Junie Only

```bash
# Install in ./.junie/skills/dna/
dna skills --destination=junie
```

### Install In Any Skills Directory

```bash
# Install in /path/to/skills/dna/
dna skills --destination=/path/to/skills

# Install in ./custom/skills/dna/
dna skills --destination ./custom/skills
```

### Update The Installed Skill

```bash
# Run the same command again, e.g., after a DNA update
dna skills
```

## After Installing

- **Commit the skill**: at `repo` level, files are not staged in git. Commit the installed directory, e.g., `.agents/skills/dna/`, so that your teammates and their agents get the skill.
- **Don't edit the installed copy**: it is overwritten the next time `dna skills` is executed.
- **Start a new agent session**: agents load newly installed skills at the start of a session.

## Notes

### Docker Build Context

The deploy, ci-tests and slurm images copy the whole repository. A skill installed at `repo` level is copied into those images unless its directory is listed in the repository `.dockerignore` file. The file created by `dna init` excludes `/.junie/` but not `.agents/` or `.claude/`.

When a `.dockerignore` file exists and does not list the destination directory, `dna skills` prints a hint. Add the entry that matches your destination:

```
/.agents/
/.claude/
```

### Configuration Scheme Patch Prompt

Like every `dna` command executed in a DNA project, `dna skills` first checks the project configuration scheme version. If the project is outdated, DNA asks `[y/N/a]` for each missing resource before installing the skill. See [Configuration Scheme Patching](../project_initialization_and_configuration.md#configuration-scheme-patching).

### Removing The Skill

There is no uninstall command. Delete the installed `dna` skill directory:

```bash
rm -r .agents/skills/dna
```

## Troubleshooting

### Not At Repository Root

**Problem**: "Cwd is not at repository root" error.

**Solutions**:
1. **Move to the repository root**:
   ```bash
   cd "$(git rev-parse --show-toplevel)"
   dna skills
   ```

2. **Install elsewhere**: use `--install-level=global` or `--destination=<path>`, which do not require a git repository.

### Invalid Destination Value

**Problem**: "Invalid --destination value" error for a directory name such as `skills`.

**Solution**: A path must contain a `/`. Write the directory with a leading `./`:
```bash
dna skills --destination=./skills
```

### Install Path Is A Symlink

**Problem**: "The install path ... is a symlink" error.

**Cause**: The command refuses to write through a symlinked `dna` skill directory, so that updating the skill never deletes files outside of it.

**Solution**: Remove the symlink, then run the command again.

### The Agent Does Not See The Skill

See the troubleshooting section of the [AI agent skill guide](../ai_agent_skill.md#troubleshooting).

## See Also

- [AI Agent Skill](../ai_agent_skill.md) - Install and use the `dna` skill with Junie, Air and Claude Code
- [dna init](init.md) - Initialize DNA projects
- [dna update](update.md) - Update DNA to the latest version
- [Project Initialization & Configuration](../project_initialization_and_configuration.md) - Project setup and configuration

## Navigation

- [← Back to Command Reference](../dna.md)
- [← Back to Main README](../../README.md)
