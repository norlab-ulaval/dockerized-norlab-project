---
sessionId: session-261226-124716-1mhf
---

# Requirements

### Overview & Goals

Write two Markdown files in `/Users/redleader/PycharmProjects/NorLab-TeamCity-Server-infrastructure`, so that a new session opened there can continue without this conversation. **Neither file exists yet**: this proposal contains their full text for review.

| File to create | Content |
|---|---|
| `.junie/ai_artifact/reports/norlab_cicd_server_disk_failure_report_20261226.md` | The **Report** tab: findings, server state, drive order, replacement procedure |
| `.junie/plans/replace-data-drive-and-migrate-teamcity.md` | The **Next-session plan** tab: ordered work with checks |

In the files, the bold first line of each tab becomes the level 1 title and every heading moves up one level.

### Scope

**In scope**
- Create the two files and their directories.
- Check the facts that may have changed (services, disk errors, builds) with read-only commands just before writing.

**Out of scope**
- Any change to the server, including the NVMe migration.
- Ordering the drive.
- Editing the infrastructure repository's existing docs and scripts. That is stage 5 of the next-session plan.
- Staging or committing. The repository is private, but the files contain IP addresses, serial numbers and security notes, so review them before sharing.

### Acceptance criteria

- A reader can order the drive from the report alone.
- The replacement procedure covers preparation, installation, checks, rollback and disposal.
- Each document states what was not verified.
- No password, token or database credential appears in either file.

### Choice to confirm

The report recommends a **4 TB CMR hard drive** as the default order. SSDs are much faster for builds, but Samsung's US store lists 2 TB at US$879.99. Tell me if you prefer the SSD; only the order section changes.

# Report

**NorLab CI/CD server: data drive failure report**

- **Created:** 2026-12-26
- **Server:** `norlab-cicd-server`, `132.203.26.125`, SSH user `frosty-beaver`
- **Companion plan:** `replace-data-drive-and-migrate-teamcity.md`
- All times are UTC. Server state was last read on 2026-12-26 at 20:07.

### 1. Summary

- TeamCity was slow because its data drive, `/dev/sda`, is failing. **Replace it.**
- Stopping the old BuildKit container stopped the read errors. TeamCity and both x86 agents are running again.
- The drive is still in use and still holds TeamCity's data, its database and all Docker storage.
- **Do not wait for the new drive:** first move TeamCity's data (about 36 GB) to the healthy NVMe, which has 363.76 GB unallocated.
- **Order:** one 4 TB, 3.5-inch, SATA, CMR, 7200 rpm hard drive, e.g. WD Red Pro `WD4005FFBX`, plus a SATA data cable.

### 2. What happened

| Time | Event |
|---|---|
| Dec 25, 01:01 | Read errors begin, always at sector `5736282968`, about one every 4 s |
| Dec 26, before 18:19 | TeamCity very slow. All active tasks stalled on disk about 90% of the time. 38,064 kernel errors counted |
| Dec 26, about 18:19 | TeamCity, agents and BuildKit stopped. Errors stop |
| Dec 26 | Old BuildKit container, six BuildKit cache volumes and Docker's build cache removed, freeing about 210 GB. Images kept |
| Dec 26 | Safety copy of the essential TeamCity data made on the NVMe |
| Dec 26, 18:58 | TeamCity server started in 48 s. Database opened normally |
| Dec 26, 19:03 | Both x86 agents connected and started builds. BuildKit container recreated automatically |
| Dec 26, about 19:26 | SMART check confirms unreadable sectors |

The likely trigger was BuildKit repeatedly reading the bad sector. The sector was never traced to a file. The initial zombie process and the CPU load were not the cause.

### 3. Disk health

| | Failing data drive | System drive |
|---|---|---|
| Model | Seagate BarraCuda `ST3000DM008-2DM166` | Samsung SSD 960 EVO 500 GB |
| Serial | **`Z504HYQ7`** | `S3EUNB0J536983T` |
| Device | `/dev/sda` | `/dev/nvme0n1` |
| Bad sectors / media errors | **16 pending, 16 uncorrectable** | 0 |
| Reported uncorrectable errors | **38,476** | Not applicable |
| Age / wear | 74,475 power-on hours (about 8.5 years) | 10% used, 100% spare |
| SMART overall | "PASSED" | "PASSED" |

Ignore the "PASSED" result for the hard drive: it already cannot read some sectors. No new kernel read errors were logged between BuildKit's stop and 20:07. Full output: `~/disk_health_20261226.txt` on the server.

### 4. Server state

| Item | Value |
|---|---|
| OS | Ubuntu 24.04.5, kernel `6.8.0-155-generic` |
| Motherboard | Gigabyte X99-Ultra Gaming, BIOS F6 |
| CPU / RAM / GPU | i7-6850K / 15 GiB usable / GeForce GTX 1050 |
| `/` | 98 GB on NVMe LVM (`ubuntu-vg`), 70% used |
| `/media/data_storage` | `/dev/sda1`, ext4, 2.7 TB, 776 GB used, 12% of inodes used |
| Data filesystem UUID | `2aab9b85-6028-4a67-9e76-8f6ed3b16418` |
| TeamCity | 2025.11.8, `/opt/TeamCity`, http://132.203.26.125:8111 |
| TeamCity data | `/media/data_storage/Teamcity_data`, internal HSQLDB database |
| Docker data | `/media/data_storage/docker`, default runtime `nvidia` |
| Agents | 1 and 2 enabled. Agent 3 disabled |
| arm64 builders | `jetson-nx` `132.203.26.220`, `jetson-agx` `132.203.26.187` |

Services:

```text
teamcity-server-start-on-boot.service
teamcity-agent-1-start-on-boot.service
teamcity-agent-2-start-on-boot.service
```

The old location is configured in:

- `/opt/TeamCity/conf/teamcity-startup.properties`: `teamcity.data.path`
- `~/.bashrc`: `TEAMCITY_DATA_PATH`
- `/etc/docker/daemon.json`: `data-root`
- `/opt/TeamCity_Agent_1/conf/buildAgent.properties` and the same file for agent 2: `teamcity.docker.data.path`
- `/etc/fstab`: `/dev/sda1 /media/data_storage ext4 defaults 0 2`

The new drive will use the same mount point, so the Docker and agent settings do not change.

#### Backups

- `~/teamcity_essential_backup_20261226` (1.1 GB, on the NVMe): database, configuration and plugins, checked by checksum. It excludes 25 GB of artifacts, caches and old backups, and may contain credentials. A restore was not tested.
- The newest full-size TeamCity backup, dated 2026-01-13, is **on the failing drive**.
- No off-machine copy was made during this session, and none is known.

#### Docker

- 3,528 images use 728.7 GB, but 3,492 are untagged. The drive also holds an old `.Trash-1001` folder.
- The tagged images are mostly `norlabulaval/*`, `dockerized-norlab-l4t-base-image-*` and public base images. It was not checked whether every tag is on Docker Hub or can be rebuilt.

### 5. Replacement drive order

#### Required specifications

| Requirement | Value | Reason |
|---|---|---|
| Interface | SATA 6 Gb/s, **not SAS** | Matches the motherboard |
| Form factor | 3.5-inch internal | Same as the current drive |
| Capacity | 4 TB (3 TB minimum) | 776 GB used now, mostly removable images |
| Recording | **CMR, not SMR** | SMR slows down under sustained build writes |
| Speed | 7200 rpm | Matches the current drive |
| Condition | New, 5-year warranty | Avoid used or renewed units |

#### What to order

| Priority | Model | Notes |
|---|---|---|
| **Default** | WD Red Pro 4 TB, **`WD4005FFBX`** | CMR, 7200 rpm, 256 MB cache, 550 TB/year, 5 years |
| Equivalent | Seagate IronWolf Pro 4 TB, `ST4000NT001` | CMR, 7200 rpm, 550 TB/year, 5 years |
| Faster, costlier | Samsung 870 EVO 2 TB, `MZ-77E2T0B/AM` | SATA SSD, 1,200 TBW, 5 years. Also needs a 2.5-to-3.5-inch bracket |

Also order:

- 1 SATA III data cable with latch, about 50 cm.
- Drive screws (6-32 UNC for a 3.5-inch drive), unless the case is tool-free.
- A SATA power splitter or extension, only if no power connector is free.

Indicative US prices found on 2026-12-26: about US$278 for the `WD4005FFBX`, from a price tracker, and US$879.99 for the 2 TB SSD at Samsung's US store. Get a Canadian quote.

The SSD suits Docker builds better because they read and write many small files. Choose it if build speed justifies the price.

#### Check inside the case before ordering

- [ ] A free 3.5-inch bay. The case model is unknown.
- [ ] A free SATA power connector. The power supply model is unknown.
- [ ] A free SATA port. The board has 10. The old drive is on the `sSATA` controller, whose other three links show nothing connected. The main `SATA3 0~5` controller was not listed by the system, so prefer a free **`sSATA3`** port.

Do not order an M.2 drive: the board's only M.2 storage slot appears to be taken by the system NVMe.

### 6. Replacement procedure

The new drive is installed **beside** the old one, which stays read-only as a fallback. Docker starts empty instead of copying hundreds of gigabytes from a failing disk.

> **Warning:** `/etc/fstab` currently requires `/dev/sda1` at boot. Removing the drive without editing that line can leave the server in emergency mode, and adding a drive can change the `/dev/sdX` names. Follow section 6.2 before touching hardware.

#### 6.1 Before the appointment

- [ ] TeamCity's data is on the NVMe and the server works from there (plan stage 1).
- [ ] Someone confirmed which tagged images must be kept. Push or `docker save` them to another disk first, because exporting them later from the read-only drive would be difficult.
- [ ] A monitor and keyboard are available at the server.
- [ ] Users are warned and no builds are running.

#### 6.2 Prepare the software and shut down

```bash
sudo systemctl disable --now teamcity-agent-1-start-on-boot teamcity-agent-2-start-on-boot
sudo systemctl disable --now teamcity-server-start-on-boot
pgrep -af java
```

**Continue only if `pgrep` prints nothing.**

```bash
sudo systemctl disable --now docker.service docker.socket
sudo umount /media/data_storage
```

If `umount` reports that the drive is busy, find the process with `sudo fuser -vm /media/data_storage` before continuing.

```bash
sudo cp -a /etc/fstab /etc/fstab.before-drive-swap
sudo mkdir -p /media/data_storage_old
sudo sed -i 's#^/dev/sda1[[:space:]]\+/media/data_storage[[:space:]].*#UUID=2aab9b85-6028-4a67-9e76-8f6ed3b16418 /media/data_storage_old ext4 ro,nofail 0 0#' /etc/fstab
sudo systemctl daemon-reload
sudo findmnt --verify
cat /etc/fstab
```

Check that the old drive's line now starts with `UUID=` and ends with `ro,nofail 0 0`. The last `0` prevents an automatic `fsck` on the failing drive. Then run `sudo poweroff`.

#### 6.3 Install the drive

1. Switch off the power supply, unplug it and press the power button once.
2. Touch bare metal on the case or wear an anti-static strap.
3. Find the old drive by its serial, `Z504HYQ7`. Leave it connected.
4. Mount the new drive in a free bay. Note its **serial number**.
5. Connect SATA power, and the data cable to a free `sSATA3` port.
6. Close the case, reconnect the power and boot. If boot stops, check that the BIOS still boots from the Samsung NVMe.

#### 6.4 Identify and test the new drive

```bash
lsblk -d -o NAME,SIZE,MODEL,SERIAL,TRAN
ls -l /dev/disk/by-id/ | grep ata-
```

Set the variable to the **new** drive, matching the serial on its label:

```bash
NEW=/dev/disk/by-id/ata-REPLACE_WITH_NEW_MODEL_AND_SERIAL
case "$NEW" in *Z504HYQ7*) echo "STOP: this is the old drive";; esac
lsblk "$NEW"
sudo wipefs -n "$NEW"
sudo smartctl -a "$NEW"
sudo smartctl -t long "$NEW"
```

For a new drive, `wipefs -n` should print nothing. The last command starts a long test and prints its expected duration.

After the test, run `sudo smartctl -a "$NEW"` again. Continue only if it completed without error, with 0 reallocated, pending and uncorrectable sectors. Otherwise return the drive.

#### 6.5 Format and mount

**This erases the drive in `$NEW`. Check it again first.**

```bash
sudo parted -s "$NEW" mklabel gpt mkpart data_storage ext4 1MiB 100%
sudo udevadm settle
sudo mkfs.ext4 -L data_storage "${NEW}-part1"
NEW_UUID=$(sudo blkid -s UUID -o value "${NEW}-part1")
echo "$NEW_UUID"
```

**Continue only if a UUID is printed.**

```bash
echo "UUID=${NEW_UUID} /media/data_storage ext4 defaults,nofail,x-systemd.device-timeout=30s 0 2" | sudo tee -a /etc/fstab
sudo systemctl daemon-reload
sudo findmnt --verify
sudo mount /media/data_storage
findmnt /media/data_storage
sudo chown frosty-beaver:norlabserveradmin /media/data_storage
```

`findmnt` must show the new drive. Do not run `chown -R` here once Docker uses the drive: it would damage image file ownership.

#### 6.6 Restart Docker

This drop-in stops Docker from starting without the drive and filling the system disk:

```bash
sudo mkdir -p /etc/systemd/system/docker.service.d
printf '[Unit]\nRequiresMountsFor=/media/data_storage\n' | sudo tee /etc/systemd/system/docker.service.d/data-storage.conf
sudo systemctl daemon-reload
sudo systemctl enable --now docker.socket docker.service
docker info | grep -E 'Root Dir|Default Runtime'
docker run --rm hello-world
docker run --rm --gpus all ubuntu:24.04 nvidia-smi
```

Expected: root directory `/media/data_storage/docker`, default runtime `nvidia`.

#### 6.7 Restart TeamCity

```bash
sudo systemctl enable --now teamcity-server-start-on-boot
tail -f /opt/TeamCity/logs/teamcity-server.log
```

Once the web page loads:

```bash
sudo systemctl enable --now teamcity-agent-1-start-on-boot teamcity-agent-2-start-on-boot
```

Run one x86 build and one arm64 build. If `buildx` reports a missing builder, use `ntsi_agent_scripts/setup_remote_docker_builder/2_run_on_host/add_remote_node_to_docker_builder.bash`. The old container's settings are in `~/buildx_buildkit_norlab_ci_server.inspect.json`.

#### 6.8 Final checks

```bash
findmnt /media/data_storage
findmnt /media/data_storage_old
journalctl -k -b --no-pager | grep -iE 'critical medium|I/O error'
```

Reboot once and confirm that the mounts, Docker, TeamCity and both agents return.

#### 6.9 Rollback

Before 6.6, nothing on the old drive has changed:

```bash
sudo umount /media/data_storage /media/data_storage_old
sudo cp -a /etc/fstab.before-drive-swap /etc/fstab
sudo sed -i 's#^/dev/sda1 #UUID=2aab9b85-6028-4a67-9e76-8f6ed3b16418 #' /etc/fstab
sudo systemctl daemon-reload
sudo mount /media/data_storage
sudo systemctl enable --now docker.socket docker.service
```

If `umount` says that one of the two is not mounted, continue. Then start TeamCity as in 6.7. After 6.6, first stop the agents, TeamCity and Docker, and remove the Docker drop-in. TeamCity's data stays on the NVMe either way.

#### 6.10 Retire the old drive

1. Keep it connected, read-only, until several x86 and arm64 builds have passed and nobody needs its content.
2. Remove its `/media/data_storage_old` line from `/etc/fstab`, run `sudo systemctl daemon-reload` and power off.
3. Remove the drive with serial `Z504HYQ7`, then boot and repeat 6.8.
4. Have it physically destroyed through the university's disposal process. It holds TeamCity data that may include credentials, and unreadable sectors make a software wipe unreliable.

### 7. Other findings

- **CVE-2026-136858:** lets an attacker take over build agents, with attacks reported from December 3. The patch is active, but its file is dated December 22, so the server was probably exposed before then. No search for signs of an attack was made. Review the **Agents** page and plan an upgrade to 2026.1.7 or later.
- **CVE-2026-63077:** the log error `Unable to apply security patch` is harmless. Version 2025.11.8 includes the fix, so plugin `fix_CVE_2026_63077` can be removed.
- **Database:** the internal HSQLDB is not meant for production. Plan a PostgreSQL migration.
- **Agent 2:** cannot delete some folders in `/opt/TeamCity_Agent_2/work/.old` (371 MB). Not urgent.
- **Repository documentation:** `ubuntu_headless_server_README_first.md` mounts the drive as `/dev/sda1`, and `.env` lists TeamCity `2023.05.2`, not the installed version.

### 8. Not verified

- Whether the builds started at 19:03 passed.
- The case, free bays and power connectors.
- Whether the needed Docker images exist elsewhere.
- Restoring the safety copy.
- The procedure in section 6, which has not been run.

### 9. Conclusion

The server works, but its only known full copy of TeamCity's data is on a failing drive. Move that data to the NVMe now, order the 4 TB drive, then follow section 6.

### 10. Sources

- [Gigabyte GA-X99-Ultra Gaming specifications](https://www.gigabyte.com/us/Motherboard/GA-X99-Ultra-Gaming-rev-10/sp)
- [WD Red Pro 4 TB specifications and price](https://www.maxmybuild.com/storage/hard-drives/wd-red-pro/4tb)
- [4 TB hard drive comparison](https://datacenterdisk.com/which-4tb-hard-drive-to-buy)
- [Samsung 870 EVO](https://www.samsung.com/us/memory-storage/sata-ssd/870-evo-sata-2-5-ssd-4tb-sku-mz-77e4t0b-am)

# Next-session plan

**Replace the data drive and migrate TeamCity**

- **Created:** 2026-12-26
- **Status:** not started
- **Read first:** `norlab_cicd_server_disk_failure_report_20261226.md`, in `.junie/ai_artifact/reports/`

### Goal

TeamCity's data is on the healthy NVMe, Docker is on a new data drive, and backups and disk alerts exist.

### Rules for the session

- Connect with `ssh frosty-beaver@132.203.26.125`. `sudo` needs the user's password, so the user runs those commands.
- Check the state read-only before each stage. It may have changed since the report.
- Do not run `fsck` or a repair on the old drive while it holds the only copy of any data.
- Ask before interrupting builds or deleting data.

### Start here

```bash
ssh frosty-beaver@132.203.26.125 '
  systemctl is-active teamcity-server-start-on-boot teamcity-agent-1-start-on-boot teamcity-agent-2-start-on-boot
  journalctl -k --since "2026-12-26 18:19:20" --no-pager | grep -ciE "critical medium|I/O error"
  findmnt /media/data_storage; findmnt /media/teamcity_nvme
  tail -5 /opt/TeamCity/logs/teamcity-activities.log'
```

- **Errors are 0 and `teamcity_nvme` is missing:** start stage 1.
- **Errors are increasing:** ask the user to stop the agents, then run `docker stop buildx_buildkit_norlab_ci_server`, and do stage 1 immediately.
- **`teamcity_nvme` is mounted:** stage 1 has started. Check which data path is active before continuing.

### Stage 1: Move TeamCity's data to the NVMe

**Do this now; it does not depend on the new drive.**

#### 1a. First copy, with TeamCity running

Preferably wait until the builds finish.

```bash
sudo lvcreate -L 100G -n teamcity-data ubuntu-vg &&
sudo mkfs.ext4 /dev/ubuntu-vg/teamcity-data &&
sudo mkdir /media/teamcity_nvme &&
echo '/dev/ubuntu-vg/teamcity-data /media/teamcity_nvme ext4 defaults 0 2' | sudo tee -a /etc/fstab &&
sudo systemctl daemon-reload &&
sudo mount /media/teamcity_nvme &&
sudo ionice -c3 rsync -aHAX --info=progress2 /media/data_storage/Teamcity_data /media/teamcity_nvme/
```

"File has vanished" warnings are normal. On `Input/output error`, stop and record the file names.

#### 1b. Switch over, with no builds running

```bash
sudo systemctl stop teamcity-agent-1-start-on-boot teamcity-agent-2-start-on-boot
sudo systemctl stop teamcity-server-start-on-boot
pgrep -af java
```

**Continue only if `pgrep` prints nothing.**

```bash
mountpoint /media/teamcity_nvme &&
sudo rsync -aHAX --delete --info=progress2 /media/data_storage/Teamcity_data/ /media/teamcity_nvme/Teamcity_data/ &&
sudo sed -i.bak 's#/media/data_storage/Teamcity_data#/media/teamcity_nvme/Teamcity_data#' /opt/TeamCity/conf/teamcity-startup.properties &&
sed -i.bak 's#/media/data_storage/Teamcity_data#/media/teamcity_nvme/Teamcity_data#' ~/.bashrc &&
unset TEAMCITY_DATA_PATH &&
sudo mkdir -p /etc/systemd/system/teamcity-server-start-on-boot.service.d &&
printf '[Unit]\nRequiresMountsFor=/media/teamcity_nvme\n' | sudo tee /etc/systemd/system/teamcity-server-start-on-boot.service.d/data.conf &&
sudo systemctl daemon-reload &&
sudo systemctl start teamcity-server-start-on-boot
```

#### Checks

- The startup log shows the new data directory and no database errors.
- The web page loads, and projects and build history are present.
- Start the agents. One x86 build passes.

#### Rollback

Stop TeamCity, restore the two `.bak` files and start it again. Changes made after the switch are lost. Keep the original data untouched.

### Stage 2: Order the drive

This can run in parallel with stage 1.

- Check for a free bay, SATA power connector and `sSATA3` port.
- Confirm the model: `WD4005FFBX` by default, or the SSD option.
- Order the drive and cable listed in report section 5.
- Decide which tagged Docker images must be saved.

**If the old drive fails before delivery:** TeamCity's data is safe after stage 1, but x86 builds stop. As a stopgap, create a second NVMe volume for an empty Docker data directory. About 263 GB will remain unallocated, so watch its usage.

### Stage 3: Install the new drive

Requires stage 1 to be verified and the drive to be delivered.

- Follow report sections 6.1 to 6.8 in order.
- Stop if the new drive's long SMART test fails.
- Keep the old drive connected and read-only.

**Done when** Docker uses the new drive, one x86 and one arm64 build pass, and everything returns after a reboot.

### Stage 4: Add backups and disk alerts

- Schedule TeamCity backups, and copy them from the NVMe to `/media/data_storage/teamcity_backups`.
- Restore one backup in a separate location to prove that it works.
- Agree on an off-machine destination. Two drives in one machine do not protect against theft, fire or a power fault.
- Enable `smartd` for both drives, with an alert that someone receives, and send a test alert.
- Limit the BuildKit cache and schedule pruning of untagged images.

**Done when** a scheduled backup has run, a restore has worked and a test alert has arrived.

### Stage 5: Update this repository

- `ntsi_workstation_config_script/ubuntu_headless_server_README_first.md`:
  - Mount by UUID with `nofail` instead of `/dev/sda1`.
  - Fix the step numbering, and update the TeamCity data directory note.
  - Warn against `chown -R` once Docker uses the drive.
- Add `ntsi_workstation_config_script/data_drive_replacement.md`, based on the procedure as it was actually run.
- Document the `RequiresMountsFor` drop-ins, backups and `smartd`.
- Review `NTSI_TEAMCITY_VERSION=2023.05.2` in `.env` against the installed version. Check how `fetch_and_install_jetbrain_teamcity.bash` uses it before changing it.
- `teamcity_server_configuration.bash` asks for the data path, so it needs no path change.

### Stage 6: Retire the old drive

Follow report section 6.10 after several successful builds and the user's approval.

### Follow-up, outside this plan

- Review the server for signs of CVE-2026-136858 exploitation and upgrade TeamCity. **Do the review soon.**
- Migrate from HSQLDB to PostgreSQL.

### Decisions needed from the user

1. Hard drive or SSD.
2. When TeamCity can be interrupted for stages 1b and 3.
3. Which Docker images to keep.
4. Where off-machine backups go, and who receives disk alerts.

### Prompt for the new session

```text
Read .junie/ai_artifact/reports/norlab_cicd_server_disk_failure_report_20261226.md
and .junie/plans/replace-data-drive-and-migrate-teamcity.md.
Check the server's current state read-only, then guide me through stage 1.
```

# Validation

### Checks after writing

- Both files exist at the paths in the Requirements tab, and no existing file was overwritten.
- The report's and plan's references to each other use the right file names.
- Every shell block passes `bash -n`. This checks syntax only; no server command is run.
- The `fstab` edits in report sections 6.2 and 6.9 give the expected lines on a temporary copy of the current `fstab`, using GNU `sed` as on the server.
- A search finds no password, token or database credential.
- `git status` shows the files as untracked, with nothing staged.

### Limits

The migration and drive replacement commands cannot be fully tested without changing the server. The report says so.

# Delivery Steps

###   Step 1: Write the consolidated report in the infrastructure repository
The report exists in the infrastructure repository and is enough to order and replace the drive.

- Re-read the service, disk error and build status with read-only commands, and update the report if they changed.
- Create `.junie/ai_artifact/reports/norlab_cicd_server_disk_failure_report_20261226.md` from the **Report** tab.
- Check the syntax of its shell blocks.
- Test the two `fstab` edits on a temporary copy, with GNU `sed`.
- Confirm that it contains no credentials.

###   Step 2: Write the next-session plan and verify the handoff
A new session can start from the plan without this conversation.

- Create `.junie/plans/replace-data-drive-and-migrate-teamcity.md` from the **Next-session plan** tab.
- Check the syntax of its shell blocks.
- Check the file names and section numbers that the two documents cite.
- Confirm with `git status` that both files are untracked and nothing is staged.
- Give the user both paths and the prompt for the new session.