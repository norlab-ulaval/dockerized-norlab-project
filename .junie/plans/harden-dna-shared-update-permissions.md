---
sessionId: session-261223-153920-1wf5
---

# Requirements

### Overview & Goals
The previous change made every DNA update run with group-writable permissions. That is right for the shared TeamCity install but unsafe on single-user installs (for example macOS, where users share the `staff` group). This plan makes group sharing apply only to installs that are actually shared, and makes the repair hint safe to follow on any machine.

Your server repair (`chmod -R g+rwX`, setgid on directories, `core.sharedRepository group`) means the TeamCity install will be detected as shared by both checks below, so its behaviour stays as it is now.

### Scope
**In scope**
- Turn on group sharing during an update only when the DNA install is shared.
- Stop forcing `umask 0002`; only lift the group restriction and keep the rest of the caller's umask.
- Read the group name for the repair hint from the DNA folder instead of hardcoding `norlabserveradmin`.
- Stop showing the repair hint for SSH authentication errors (`Permission denied (publickey)`).
- Don't suggest group sharing in the hint on a non-shared install.
- Bats tests for all of the above, and a short section in `documentation/command/update.md`.

**Out of scope**
- A `flock` around the update for two agents updating at once.
- The shared `/tmp/.dna_last_update_check` timestamp file.
- Setting `UMask=0002` in the TeamCity agent systemd unit (a server change, still recommended).

### Functional Requirements
1. An install counts as shared when either is true:
   - `core.sharedRepository` is set in the DNA repository to a sharing value (anything other than empty, `umask`, `false` or `0`);
   - the `DNA_ROOT` directory is group-writable.
2. On a shared install, update Git commands run with `core.sharedRepository=group` and with the group bits removed from the current umask. The "other" bits are never loosened (`0022` becomes `0002`, `0027` becomes `0007`, `0077` becomes `0007`).
3. On a non-shared install, update commands run with the caller's umask and Git config untouched.
4. On a shared install, the permission hint prints the repair command with the group that owns `DNA_ROOT`.
5. On a non-shared install, the permission hint only says to check ownership of `DNA_ROOT`; it prints no `chgrp`, `g+rwX` or `core.sharedRepository` commands.
6. The hint is not printed for SSH or remote authentication failures.
7. The hint is still only printed, never executed.

# Technical Design

### Current Implementation
- `src/lib/core/utils/update_helper.bash`
  - `dna::update_run_with_shared_permissions` always sets `umask 0002` and injects `core.sharedRepository=group` through `GIT_CONFIG_COUNT/KEY/VALUE` in a subshell.
  - `dna::update_print_permission_hint` matches `insufficient permission|Permission denied|unable to create|failed to write object` and prints a command containing `chgrp -R norlabserveradmin`.
- `src/lib/commands/update.bash` calls the wrapper around `dna::update_fetch_remote_latest_version` and `dna::update_perform_update`. No change is needed there.

### Key Decisions
- **Sharing is detected, not configured.** There is no new env variable; the install's own state (Git config or directory mode) decides. An admin who already made the install shared gets sharing, and nobody else does.
- **Clear all group bits of the umask (`& ~0070`), not only group-write.** Clearing only the write bit turns a `0077` umask into `0057`, which gives files the group can write but not read. Once an install is known to be shared, full group access is the coherent result. This differs slightly from the review wording ("only remove the group-write restriction"); the "other" bits stay untouched either way.
- **Use `ls -ld` to read mode and group.** `stat` flags differ between GNU and BSD/macOS; `ls -ld` output (mode in field 1, group in field 4) is the same on both.
- **The hint depends on the install type.** Advising a single-user install to become group-writable would recreate the risk through documentation.

### Proposed Changes
All code changes are in `src/lib/core/utils/update_helper.bash`.
- Add `dna::update_is_shared_install`, which implements requirement 1. It reads the config with `git -C "${DNA_ROOT}" config --get core.sharedRepository 2>/dev/null` and treats any failure as "not set".
- Change `dna::update_run_with_shared_permissions`:
  - not shared: run `"$@"` directly and return its status;
  - shared: in the existing subshell, compute the new umask from the current one, then export the Git config variables as today.
- Change `dna::update_print_permission_hint`:
  - narrow the match to local filesystem errors: `insufficient permission`, `failed to write object`, `unable to create .*Permission denied`, `cannot (open|create|lock) .*Permission denied`, `unable to unlink`;
  - return without output when the text contains `Permission denied (publickey` or `Could not read from remote repository`;
  - shared install: print the existing command with the detected group; if the group can't be read, print `<group>` as a placeholder;
  - non-shared install: print one line asking to check that the current user owns `DNA_ROOT`.
- Add a "Shared installation" section to `documentation/command/update.md`: how sharing is detected, the one-time admin setup, and the advice to run CI agents with `UMask=0002`.

### Data Models / Contracts
| Function | Contract |
|---|---|
| `dna::update_is_shared_install` | Reads `DNA_ROOT`; returns 0 if the install is shared between users, 1 otherwise. |
| `dna::update_run_with_shared_permissions <command> [args...]` | Runs the command and returns its status; applies group sharing only when `dna::update_is_shared_install` succeeds. |
| `dna::update_print_permission_hint "<git output>"` | Prints remediation to stderr for local permission errors; always returns 0. |

Umask computation:
```bash
umask "$(printf '%04o' "$(( 8#$(umask) & ~8#0070 ))")"
```

### Risks
- **Bats `git` mocks.** The mocks are functions keyed on `$1`, so `git -C ... config` may hit an unhandled case. The detection must tolerate any failure or empty output; if needed, a `config` or `-C` case is added to the mocks in the two test files.
- **Ubuntu user-private groups.** A personal install with umask `0002` has a group-writable `DNA_ROOT` and is detected as shared. This is harmless: the group contains only that user, and the resulting permissions match what their umask already gives.
- **Sharing removed by hand on the server.** If someone later removes both the group-write bit on `DNA_ROOT` and the Git config, the original failure returns. The new documentation section covers this.

# Testing

### Validation Approach
Run the two bats files through `tests/run_bats_core_test_in_n2st.bash` (docker), as in the previous round, plus `bash -n` on the changed scripts. All existing tests (25 in `test_update.bats`, 14 in `test_update_helper.bats`) must still pass.

### Test Changes
In `tests/tests_bats/test_update_helper.bats`:
- `dna::update_is_shared_install`
  - `DNA_ROOT` mode `755` and no config: returns 1.
  - `DNA_ROOT` mode `775`: returns 0.
  - mode `755` with config value `group`: returns 0.
  - config value `umask` or `false`: returns 1.
- `dna::update_run_with_shared_permissions`
  - non-shared: umask unchanged inside the command and `GIT_CONFIG_COUNT` unset.
  - shared with umask `0027`: inner umask `0007` and the Git config variables set; the outer umask is restored. This replaces the current test that expects `0002` unconditionally.
  - shared with an existing `GIT_CONFIG_COUNT=1`: the new key is added at index 1 and the count becomes 2.
  - the wrapped command's exit status is returned in both modes.
- `dna::update_print_permission_hint`
  - shared: output contains `chgrp -R <actual group of DNA_ROOT>` and does not contain `norlabserveradmin`. This replaces the current assertion.
  - non-shared: output contains no `chgrp`, `g+rwX` or `core.sharedRepository`.
  - `git@github.com: Permission denied (publickey).`: no output.
  - unrelated error text: no output, status 0.

### Edge Cases
- `DNA_ROOT` path with spaces stays quoted in the hint through `printf %q`.
- A non-numeric `GIT_CONFIG_COUNT` is still treated as 0.

# Delivery Steps

###   Step 1: Apply group sharing only on shared installs
DNA update commands use group-writable permissions only when the install is detected as shared, and never loosen the "other" umask bits.

- Add `dna::update_is_shared_install` to `src/lib/core/utils/update_helper.bash` (Git config `core.sharedRepository` or group-writable `DNA_ROOT`, read with `ls -ld`).
- Change `dna::update_run_with_shared_permissions` to run the command untouched on non-shared installs.
- On shared installs, replace the forced `umask 0002` with the current umask minus its group bits.
- Make the detection tolerate the bats `git` mocks; add a `config` case to the mocks in `test_update.bats` and `test_update_helper.bats` if needed.
- Add the detection and wrapper tests to `tests/tests_bats/test_update_helper.bats`, replacing the test that expects `0002` unconditionally.
- Run both bats files and confirm the existing tests still pass.

###   Step 2: Make the permission hint portable and accurate
The repair hint names the real group of the DNA folder, appears only for local filesystem permission errors, and does not advise group sharing on single-user installs.

- In `dna::update_print_permission_hint`, read the group of `DNA_ROOT` with `ls -ld` and remove the hardcoded `norlabserveradmin`; fall back to `<group>` if it can't be read.
- Narrow the error match to local filesystem errors and skip SSH or remote authentication failures.
- Print the ownership-check line instead of the sharing commands when the install is not shared.
- Update and add the hint tests in `tests/tests_bats/test_update_helper.bats` (shared, non-shared, SSH error, unrelated error).
- Add the "Shared installation" section to `documentation/command/update.md`.
- Run both bats files and `bash -n` on the changed scripts.