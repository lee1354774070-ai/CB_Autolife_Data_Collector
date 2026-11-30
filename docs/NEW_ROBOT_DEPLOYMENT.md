# Collector deployment: install, upgrade, or reconnect from a new workstation or network

[中文](NEW_ROBOT_DEPLOYMENT_zh.md) · [Operator guide](COLLECTOR_USAGE.md) · [All parameters](PARAMETER_REFERENCE.md)

Start from a new workstation, reach a robot over an approved network, install a chosen revision and verify real cameras, joints, save and resume **without sending motion commands**. The recorder runs on the robot; the workstation only needs a terminal. No particular IP, account, subnet, robot number or storage path is assumed.

## 1. Obtain the site values before running commands

| Ask | Record | Why |
|---|---|---|
| Network/device admin | Current robot IP or DNS, SSH port, Linux account and SSH host-key fingerprint | An IP is not a robot ID. Verify the device on first connection. |
| Robot admin | Physical ID, S2/S3 and controller revision, ROS domain, legacy SHM/SHM2 vs SDK 3.x ALSHM, installed sensors | Two robots of one model can have different SDKs. The Collector consumes the factory joint messages and camera channels; it is not a driver for arbitrary arms. |
| Storage admin | Expected mount source, writable data parent, free space | Home, source checkout and data volume are different locations. Never write production data to the system disk because a NAS mount disappeared. |
| VR/DAgger operator | Headset-to-robot endpoint; for DAgger also the robot-to-Thor URL, credential file, reviewed profile and task pose | Working workstation SSH proves neither of the other two routes. |

The one-step installer supports **Linux x86_64, ROS 2 Jazzy, Python 3.12 and existing Conda** (typically Ubuntu 24.04). The equipment provider must provision the matching arm/vision services, SDK and DDS configuration. The installer does not install, replace or restart them. ARM/Jetson, different kinematics and incompatible messages need separate qualification; do not reuse x86 wheels there.

<a id="wizard"></a>

## Prepare the workstation (all three routes)

**Paste one block, wait for it to finish, then paste the next.** Run each block on the indicated machine. Choose **one** route: [A. Install a new robot](#new-robot), [B. Upgrade](#existing-robot) or [C. Change workstation/network only](#existing-access). Only A/B need [D. Deployment acceptance](#after-install). Commands use Bash. The wizard does not stop collections, restart services, reset the robot or issue motion commands.

**1 · Workstation: install terminal tools.** On Ubuntu / Debian / WSL Ubuntu, if the tools are missing:

```bash
sudo apt-get update && sudo apt-get install -y bash git openssh-client python3
```

On Windows without WSL, run the following in administrator PowerShell, reboot if prompted, complete Ubuntu user setup, then open Ubuntu and run the preceding package command. An existing installation can be opened with `wsl -d Ubuntu`.

```powershell
wsl --install -d Ubuntu
```

On macOS skip the previous two blocks. Check for Command Line Tools below; finish any installer dialog before continuing. If the available Python is older than 3.9, install a supported Python first.

```bash
xcode-select -p >/dev/null 2>&1 || xcode-select --install
```

Start Bash on the workstation (skip the first block if already using Bash) and check the tools. Expect Python, Git and OpenSSH versions and the `ssh-keygen` path:

```bash
bash
```

```bash
python3 -c 'import sys; assert sys.version_info >= (3, 9), sys.version; print(sys.version.split()[0])'
git --version
ssh -V
command -v ssh-keygen
```

**2 · Workstation: open the standalone source checkout.** Paste the whole block. Press Enter on a new computer to clone GitHub `main` to the default location, or enter the **absolute path** of your existing standalone repository. Verify that `origin` points to `lee1354774070-ai/CB_Autolife_Data_Collector` and review the full SHA. A private repository requires read access; if offline, obtain a verified checkout from the release owner. An older published revision will not contain an unpublished wizard. Keep using **this Bash terminal** for workstation steps.

```bash
use_collector_repo() {
  local dir
  read -erp "Workstation checkout [$HOME/CB_Autolife_Data_Collector]: " dir
  dir=${dir:-"$HOME/CB_Autolife_Data_Collector"}
  if [[ ! -e "$dir" && ! -L "$dir" ]]; then
    git clone --branch main https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git "$dir" || return 1
  fi
  cd -- "$dir" || return 1
  [[ "$(git rev-parse --show-toplevel)" == "$(pwd -P)" ]] || { echo "Not a standalone Git checkout"; return 1; }
  git remote -v && git status --short --branch && git rev-parse HEAD
}
use_collector_repo
```

<a id="new-robot"></a>

## A. New robot: install from scratch

**A1 · Obtain site values.** Ask the administrator for the physical robot ID, current IP/DNS, login, SSH port, host-key fingerprint, model, ROS domain and expected data mount. The administrator can paste this read-only block at the **robot console**. If you already have the values, no manual login is necessary. The factory services, Jazzy and Conda listed above are prerequisites; missing vendor drivers must be provisioned for that robot, not copied from a different one.

```bash
hostname
hostname -I
id -un
uname -m
for k in /etc/ssh/ssh_host_*_key.pub; do test ! -f "$k" || ssh-keygen -lf "$k"; done
test -r /opt/ros/jazzy/setup.bash && printf 'ROS 2 Jazzy: present\n'
findmnt -o TARGET,SOURCE,FSTYPE
df -h
```

**A2 · Workstation: first SSH login (usually skip straight to A3).** A new workstation **does not need a prior manual SSH login or prior knowledge of its public key**. If password login is permitted, OpenSSH first asks you to verify the robot host fingerprint, then prompts for the robot login password without echo. After you confirm the target, the wizard can generate a missing workstation key. If your key is already authorized, a robot password is normally unnecessary. Stop on a host-key mismatch.

**Only if the administrator requires enrollment beforehand** (for example, password login is disabled), paste the command below on the workstation. It creates a missing keypair, prompting for a **local private-key passphrase**, or reuses an existing one without overwriting it. Give the administrator the **entire public line** under `Workstation public key` and its `SHA256:` fingerprint; they must authorize it for the target user via an existing trusted console/account. Never send the private file without `.pub`. Without password login or an authorized key, administrator enrollment is required.

```bash
python3 scripts/deploy_collector.py --prepare-key
```

**A3 · Workstation: launch installation.**

```bash
python3 scripts/deploy_collector.py --mode install
```

| Prompt | What to enter |
|---|---|
| Robot ID / host / user / port | Physical numeric ID, reachable IP/DNS, non-root robot login and SSH port. This is not a GitHub login. |
| Camera / env / clone / backend | Confirm the camera interface with the site. `auto` distinguishes ALSHM from legacy SHM at launch. A common new environment name is `collector`; when asked for a clone source, `-` means a fresh environment. `auto/cpu/nvjpeg` selects the backend independently of the name. |
| Model / ROS domain / data parent / helper | Site model S2/S3, vendor ROS domain, **mounted writable data parent** and factory helper Python. SDK 3.x must also import in the recorder environment. |
| Final confirmation | Verify the hostname, revision, interpreter and **actual mount**. If the system drive appears where a NAS is expected, press Enter to cancel. Otherwise type the displayed `hostname/robot-ID`. |

The robot does not need GitHub access: only the workstation's **committed HEAD** is transferred, never uncommitted files. Creating a new environment still needs package access; an existing environment is checked only. On `VERIFIED` and the intended SHA, skip B and go to **D**. If package installation fails, the authorized key may remain; see [environment recovery](ENVIRONMENT_SETUP.md) rather than deleting an environment.

<a id="existing-robot"></a>

## B. Existing robot: upgrade without replacing data

**B1 · Existing robot shell (optional read-only check):** let the operator finish with `Q` and wait for background saves. Reserve an idle maintenance window. Check the old commit, local changes and processes below. Wait for any collector, save worker or DAgger; do not kill it. Without an open shell, go to B2: the wizard repeats idle checks.

```bash
git -C "$HOME/CB_Autolife_Data_Collector" status --short --branch
git -C "$HOME/CB_Autolife_Data_Collector" rev-parse HEAD
pgrep -af '([r]ecord_lerobot_official|[b]ackground_saves|[d]agger/run|[v]r_collector_control)\.py' || true
```

**B2 · Workstation: choose the target revision.** For the reviewed local commit from step 2, confirm with `git rev-parse HEAD`. To use **published GitHub main** instead, paste this in the standalone workstation checkout after verifying `origin`. It stops on changes, local-only commits or divergence; it does not reset anything. Do not run this block on the robot.

```bash
(
  set -e
  test "$(git branch --show-current)" = main || { echo "Not on main; stop for review"; exit 1; }
  test -z "$(git status --porcelain)" || { echo "Workstation checkout is dirty; stop for review"; exit 1; }
  git fetch origin main
  git merge-base --is-ancestor HEAD FETCH_HEAD || { echo "Local main is ahead or diverged; stop for review"; exit 1; }
  git merge --ff-only FETCH_HEAD
  git rev-parse HEAD
)
```

**B3 · Workstation: launch the upgrade.**

```bash
python3 scripts/deploy_collector.py --mode upgrade
```

Enter the target values; existing site values are offered as defaults. Confirm **old SHA → new SHA**, environment and mount. The candidate is checked in a temporary directory using the existing environment **without installing or updating packages**. Only then does a clean `main` or pinned detached HEAD fast-forward. Data, logs, existing `site.env` and a reference to the old commit (`refs/collector/rollback/<old SHA>`) are retained. An identical SHA is rechecked. Active jobs, local changes/untracked files, divergent history, configuration conflicts or failed dependencies stop the upgrade; do not force-push, reset or delete data. Continue to **D** on success.

<a id="existing-access"></a>

## C. Deployed robot: only the workstation or network changed

**Do not select `install` or `upgrade`.** `connect` verifies SSH identity and login authorization only. It does not inspect or change the checkout, Conda environment, site settings or datasets, and does not require stopping an active Collector. It does not discover the robot by its old IP or reconfigure ROS, headset or Thor networking.

| Change | Procedure |
|---|---|
| New workstation, same network | Complete workstation preparation on the new computer and use **its own key**. If password login is allowed, proceed to C2. Do not copy the old private key; its existing authorization is preserved. |
| Same workstation, new Wi-Fi/subnet/IP | Reuse the existing workstation key. Get the new routed address/port from the administrator or robot console; compare against **the same robot host-key fingerprint** at the new address. |
| Both changed | First reach the new address, then authorize the new workstation key. Without password login or an authorized key, follow A2 and have the administrator enroll the new public key via an already trusted session or local console. |

**C1 · Find the address and check connectivity.** The administrator can run these read-only commands at the **robot console** and communicate the address of the correct interface and the SSH host-key fingerprint over a trusted channel:

```bash
hostname
hostname -I
for k in /etc/ssh/ssh_host_*_key.pub; do test ! -f "$k" || ssh-keygen -lf "$k"; done
```

On the **new workstation** paste this to test the single SSH endpoint. A timeout/no route needs network, VPN, VLAN or firewall attention; an open port alone does not establish identity.

```bash
python3 -c 'import socket; h=input("Robot IP/DNS: ").strip(); p=int(input("SSH port [22]: ").strip() or "22"); c=socket.create_connection((h,p),timeout=5); c.close(); print("TCP reachable; still verify the SSH host fingerprint.")'
```

**C2 · Workstation: restore SSH only; no upgrade.** In the standalone source checkout containing the wizard, enter the physical robot ID, its current address and Linux account when prompted. Select a non-default workstation key with `--identity` if needed.

```bash
python3 scripts/deploy_collector.py --mode connect
```

**C3 · Workstation: confirm success.** Expect `SSH VERIFIED` and `Next login:`. Copy the entire printed `ssh` command; in the **robot shell** check the following. No recording acceptance run is needed for access alone. If OpenSSH reports `REMOTE HOST IDENTIFICATION HAS CHANGED`, have the administrator investigate IP reuse or reinstallation. Do not disable verification, empty `known_hosts` or trust an unknown key.

```bash
hostname
id -un
```

<a id="after-install"></a>

## D. Deployment acceptance after installation or upgrade

**D1 · Workstation: open a robot shell.** Copy the **entire `ssh` command printed after `Next login:`** by the wizard. If you no longer have it, paste the following block. It prompts for your values and uses the verified host key and public-key authentication with no password fallback.

```bash
login_collector() {
  local host user port key
  read -rp "Robot IP/DNS: " host
  read -rp "SSH user [ubuntu]: " user
  read -rp "SSH port [22]: " port
  read -erp "Workstation key [$HOME/.ssh/id_ed25519]: " key
  ssh -F /dev/null -o IdentitiesOnly=yes -o StrictHostKeyChecking=yes -o PreferredAuthentications=publickey \
    -i "${key:-$HOME/.ssh/id_ed25519}" -p "${port:-22}" -l "${user:-ubuntu}" -- "$host"
}
login_collector
```

**D2 · Robot: confirm the installed revision and launcher.** In the new robot shell:

```bash
cd "$HOME/CB_Autolife_Data_Collector" && git rev-parse HEAD && test -r "$HOME/.config/autolife_collector/site.env" && bash start_lerobot_official_collect.sh --help
```

Expect the same SHA as on the workstation and the launcher help. `VERIFIED` proves an independent key login, environment qualification and a **synthetic** three-frame LeRobot write/read; it does **not** prove live recording. Site configuration was created or preserved by the wizard. Skip manual installation; go directly to [load settings and check live camera/joint inputs](#live-input), then [stationary save, resume and video decode](#stationary).

To see workstation CLI options or do an offline preview (target prompts only; no SSH, keys or writes), choose **one** of:

```bash
python3 scripts/deploy_collector.py --help
```

```bash
python3 scripts/deploy_collector.py --mode upgrade --dry-run
```

### Manual alternative

Manual sections 2–5 below are for sites that cannot use the wizard, such as bastion-only access, manual delivery without robot GitHub access, or nonstandard installations. The direct wizard does not use SSH-config aliases or jump hosts. If the wizard already completed, skip manual installation.

## 2. Workstation: establish SSH access

The workstation needs only Bash, Git and OpenSSH, not ROS, Conda, a GPU or LeRobot. Use a local Linux terminal; on macOS start `bash` and install command-line tools (`xcode-select --install`) if Git is missing. On Windows have your administrator enable WSL Ubuntu and run all workstation steps inside WSL. If Ubuntu/WSL lacks the tools, run `sudo apt update` and `sudo apt install git openssh-client` on the **workstation**. Verify `git --version` and `ssh -V`.

Wi-Fi, Ethernet or VPN all work if there is an authorized route to the SSH port. For guest-network isolation, VLANs, VPN routing or firewalls contact the network administrator. Do not expose SSH or ROS on the public internet.

**Paste this entire block in workstation Bash** and enter your values. Only enter a jump host if supplied by the administrator. It defines `ssh_robot` in this shell without editing `~/.ssh/config`.

```bash
configure_manual_ssh() {
  local host user port jump key
  read -rp "Robot IP/DNS: " host
  read -rp "Robot SSH user [ubuntu]: " user
  read -rp "Robot SSH port [22]: " port
  read -rp "Approved jump host (Enter for direct): " jump
  read -erp "Workstation key [$HOME/.ssh/id_ed25519]: " key
  KEY=${key:-"$HOME/.ssh/id_ed25519"}; ROBOT_HOST=$host; ROBOT_USER=${user:-ubuntu}; ROBOT_PORT=${port:-22}
  SSH_OPTIONS=(-o IdentitiesOnly=yes -o StrictHostKeyChecking=ask -o "IdentityFile=$KEY")
  [[ -z "$jump" ]] || SSH_OPTIONS+=(-o "ProxyJump=$jump")
  ssh_robot() { ssh "${SSH_OPTIONS[@]}" -p "$ROBOT_PORT" -l "$ROBOT_USER" -- "$ROBOT_HOST" "$@"; }
}
configure_manual_ssh
```

If the key is already authorized, just run `ssh_robot hostname`. Otherwise, if password login is allowed and `ssh-copy-id` is available, run this in the same workstation shell. Verify the host fingerprint first. If `ssh-copy-id` is absent or the site disables password login, use A2 administrator enrollment, not somebody else’s private key.

```bash
manual_enroll() (
  set -e
  python3 scripts/deploy_collector.py --prepare-key --identity "$KEY"
  pub=$(ssh-keygen -y -f "$KEY")
  if [[ ! -e "$KEY.pub" && ! -L "$KEY.pub" ]]; then
    (umask 077; set -C; printf '%s\n' "$pub" > "$KEY.pub")
  fi
  want=$(printf '%s\n' "$pub" | ssh-keygen -lf - | awk '{print $2}')
  have=$(ssh-keygen -lf "$KEY.pub" | awk '{print $2}')
  [[ -n "$want" && "$want" == "$have" ]] || { echo "Public key mismatch. Stop."; exit 1; }
  ssh_robot hostname
  ssh-copy-id -i "$KEY.pub" -p "$ROBOT_PORT" "${SSH_OPTIONS[@]}" -o "User=$ROBOT_USER" "$ROBOT_HOST"
  ssh "${SSH_OPTIONS[@]}" -o PreferredAuthentications=publickey -p "$ROBOT_PORT" -l "$ROBOT_USER" -- "$ROBOT_HOST" 'hostname; id -un; uname -m'
)
manual_enroll
```

## 3. Deliver a known revision

Record the **full commit ID** chosen by the team. The current GitHub main branch need not equal a previously qualified robot build. Choose one route below; both install to the robot user's `$HOME/CB_Autolife_Data_Collector`. For an existing checkout, inspect `git status --short --branch`, `git rev-parse HEAD` and active sessions first. Do not overwrite the checkout or hard-reset it.

**A. The robot can reach GitHub:** from the workstation run `ssh_robot` in that same workstation shell, then use the **robot shell**. A private repository requires approved read access; otherwise use B. If the chosen commit is not on remote main, do not silently substitute a different version.

```bash
(
  set -e
  read -rp 'Expected full commit SHA: ' REV
  cd "$HOME"
  test ! -e CB_Autolife_Data_Collector
  git clone --branch main --single-branch https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git CB_Autolife_Data_Collector
  cd CB_Autolife_Data_Collector
  test "$(git rev-parse --verify "$REV^{commit}")" = "$REV"
  if [ "$(git rev-parse HEAD)" != "$REV" ]; then git switch --detach "$REV"; fi
  git rev-parse HEAD
)
```

A commit older than main is deliberately checked out with detached HEAD. Recording is unaffected; select a newly qualified SHA for later updates instead of merging blindly. If the commit is absent, stop and use B. Preserve any checkout from the failed attempt; inspect it and use a fresh destination rather than overwriting it.

**B. No GitHub egress, or deploying an approved but unpushed commit:** on the **workstation**, enter the reviewed, committed standalone repository. On a fresh workstation, clone it from an approved source or obtain a verified bundle and full SHA from the release owner. A bundle does not include uncommitted files, credentials or runtime packages.

```bash
send_bundle() (
  set -e
  local tmp
  tmp=$(mktemp -d); trap 'rm -f -- "$tmp/release.bundle"; rmdir -- "$tmp"' EXIT
  git status --short --branch
  git bundle create "$tmp/release.bundle" HEAD
  git bundle list-heads "$tmp/release.bundle" HEAD
  ssh_robot 'umask 077; set -C; dest="$HOME/collector-install.bundle"; test ! -e "$dest" && test ! -L "$dest" && cat > "$dest"' < "$tmp/release.bundle"
)
send_bundle
```

**Robot shell**: run `ssh_robot` on the workstation to log in, then enter the expected SHA. Fetching the bundle's explicit `HEAD` also works when the sender has a particular commit checked out instead of main. If neither machine has package or source access, obtain approved offline media. A Git bundle is not an offline dependency installation.

```bash
(
  set -e
  BUNDLE=collector-install.bundle
  read -rp 'Expected full commit SHA from git bundle list-heads: ' REV
  DEST="$HOME/CB_Autolife_Data_Collector"
  test ! -e "$DEST"
  git init -q -b main "$DEST"
  git -C "$DEST" fetch "$HOME/$BUNDLE" HEAD
  test "$(git -C "$DEST" rev-parse FETCH_HEAD)" = "$REV"
  git -C "$DEST" checkout -q -B main FETCH_HEAD
  git -C "$DEST" remote add origin https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
)
```

## 4. Robot: install and check an isolated environment

Run the rest on the robot. Check architecture, OS, ROS path and the revision first; do not modify factory Python or system libraries. If Conda, Jazzy or the required SDK is missing, obtain the matching vendor installation first. Do not use system-wide pip as a substitute.

```bash
cd "$HOME/CB_Autolife_Data_Collector"
uname -m
cat /etc/os-release
test -r /opt/ros/jazzy/setup.bash
conda --version
git rev-parse HEAD
bash start_lerobot_official_collect.sh --help
```

For a new online environment preview the plan, then install. Backend `auto` detects CPU/NVIDIA; `--name` only names the environment. Without package access or install permission, obtain a site-provisioned environment matching this machine's ABI, skip creation and use `--check`. Also check an existing environment or choose a new name instead of overwriting it.

```bash
check_or_create_env() {
  local name base backend
  read -rp "Conda env name [collector]: " name; ENV_NAME=${name:-collector}
  read -rp "Backend [auto] (auto/cpu/nvjpeg): " backend; backend=${backend:-auto}
  base=$(conda info --base) || return 1
  if [[ ! -e "$base/envs/$ENV_NAME" ]]; then
    python3 scripts/setup_collector_env.py --name "$ENV_NAME" --backend "$backend" --dry-run &&
      python3 scripts/setup_collector_env.py --name "$ENV_NAME" --backend "$backend" || return 1
  fi
  python3 scripts/setup_collector_env.py --name "$ENV_NAME" --backend "$backend" --check || return 1
  conda run -n "$ENV_NAME" python -c 'import sys; print(sys.executable)'
}
check_or_create_env
```

The check uses synthetic JPEG, writes a three-frame dataset and checks Parquet and video decoding; it does not test hardware or prove 30 FPS. See [environment setup](ENVIRONMENT_SETUP.md) for backend choices and resuming failed installs. For SDK 3.x, the **recorder interpreter** must also import the vendor bindings; having them only in the helper environment is insufficient. Obtain the matching vendor packages or a qualified environment, not a copied Conda directory from another robot.

## 5. Robot: record site settings and inspect real inputs

**Manual installation only:** paste this on the robot and answer the prompts. An existing `site.env` is not overwritten. This is a local, operator-sourced configuration, stored outside Git with no passwords or tokens. Skip this block after a wizard install.

```bash
python3 - <<'PY'
import os, re, shlex
from pathlib import Path

def ask(prompt):
    with open("/dev/tty") as tty:
        print(prompt, end=": ", flush=True)
        return tty.readline().strip()

dest = Path.home() / ".config/autolife_collector/site.env"
if dest.exists() or dest.is_symlink():
    print("Preserving existing file:", dest)
    raise SystemExit(0)
robot = ask("Physical robot ID")
domain = ask("ROS domain [0]") or "0"
model = ask("Model (s2/s3)").lower()
data = Path(ask("Mounted writable robot data directory (absolute path)"))
py = Path(ask("Recorder Python (absolute path printed in step 4)"))
helper = ask("Factory helper Python (absolute path, Enter for none)")
camera = ask("Camera source [auto] (auto/shm/alshm/ros)") or "auto"
if not (re.fullmatch(r"[1-9][0-9]*", robot) and domain.isascii() and domain.isdecimal()
        and 0 <= int(domain) <= 232 and model in ("s2", "s3") and camera in ("auto", "shm", "alshm", "ros")
        and data.is_absolute() and data.is_dir() and os.access(data, os.W_OK | os.X_OK)
        and all(p.is_absolute() and p.is_file() and os.access(p, os.X_OK)
                for p in [py] + ([Path(helper)] if helper else []))):
    raise SystemExit("Invalid value; nothing written.")
values = dict(ROBOT_ID=robot, ROS_DOMAIN_ID=domain, ROBOT_TYPE={"s2":"autolife_s1","s3":"autolife_s3"}[model],
              LEROBOT_PY=str(py), OUTPUT_BASE_DIR=str(data), START_HAND_PRODUCER="0")
if helper: values["ROBOT_PY"] = helper
if camera != "auto": values["IMAGE_SOURCE"] = camera
os.umask(0o077)
dest.parent.mkdir(parents=True, exist_ok=True)
with dest.open("x") as out:
    for k,v in values.items(): print(f"export {k}={shlex.quote(v)}", file=out)
print("Created:", dest)
PY
```

<a id="live-input"></a>

### Robot: load site settings and check real inputs

In a fresh Bash shell load ROS, then site settings, so a hostname fallback cannot overwrite the chosen ID. Source a site-specific ROS overlay between these steps if it is outside the default location. DDS normally uses loopback on the robot. Only use a custom DDS configuration if required by the site; the probe and recorder must see the same domain/interface. SSH over a new network does not require exposing ROS to the internet.

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
: "${ROBOT_ID:?set ROBOT_ID}" "${ROS_DOMAIN_ID:?set ROS_DOMAIN_ID}" "${ROBOT_TYPE:?set ROBOT_TYPE}"
: "${LEROBOT_PY:?set LEROBOT_PY}" "${OUTPUT_BASE_DIR:?set OUTPUT_BASE_DIR}"
test -x "$LEROBOT_PY"
test -d "$OUTPUT_BASE_DIR" && test -w "$OUTPUT_BASE_DIR"
findmnt -T "$OUTPUT_BASE_DIR" -o TARGET,SOURCE,FSTYPE
df -h "$OUTPUT_BASE_DIR" /dev/shm
export CYCLONEDDS_URI="${COLLECT_CYCLONEDDS_URI:-$CYCLONEDDS_URI}"
topic="/topic_arm_whole_body_and_gripper_current_joints_status_${ROS_DOMAIN_ID}_${ROBOT_ID}"
ros2 topic info "$topic"
timeout 10s ros2 topic echo "$topic" --once
```

**Pass:** the mount source matches the site record, is writable and has headroom; ROS not only lists a topic but returns a real packet with both arms, grippers and expected targets before timeout. Use vendor-provided service names for read-only status checks; do not automatically restart services. Check which camera interface is installed:

```bash
if [ -e /dev/shm/alshm_camera_rgbd_head_rgbd ]; then
  printf '%s\n' 'SDK 3.x ALSHM detected'
  "$LEROBOT_PY" -c 'from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels'
else
  ls /dev/shm/camera_metadata_struct_{rgbd_head_color,hand_left_jpeg,hand_right_jpeg}
fi
```

For the three factory modes you can leave `IMAGE_SOURCE` unset: the launcher selects `alshm` when it detects the SDK 3.x head stream and otherwise selects `shm`. Check even on nominally identical models. Do not copy a legacy `IMAGE_SOURCE=shm` setting to an ALSHM robot. File existence is not frame delivery; decode, timestamps, and persistence are tested next. Force/tactile additionally need importable HangKai/Agile readers and fresh measurements on both sides. Leave uninstalled sensors disabled.

<a id="stationary"></a>

## 6. Accept: stationary capture, save, resume and full video decode

Use an idle, stationary robot in an approved test window; no parallel collection or control job. A site with `~/.config/autolife_collector/camera_session.json` may switch/restore factory vision settings on start/exit; coordinate this first. This test uses keyboard recording only, with no model or controller. Keep it in a new non-training directory on the verified volume.

```bash
unset VR_CONTROL SUBTASKS_JSON ACTION_MODE
CHECK_DIR="$(mktemp -d "$OUTPUT_BASE_DIR/NOT_TRAINING_install_XXXXXX")"
run_check() (
  test -n "$CHECK_DIR" && test -d "$CHECK_DIR" || exit 1
  export OUTPUT_BASE_DIR="$CHECK_DIR" COLLECTOR_MODE=keyboard ACTION_MODE=status_target
  export WITH_HEAD=0 WITH_UPPER_WAIST=0 WITH_WAIST=0 WITH_DEPTH=0
  export WITH_EEF_STATE=0 WITH_EEF_ACTION=0 WITH_FORCE=0 WITH_TACTILE=0
  export FALLBACK_ACTION_TO_STATE=0 CAMERA_ONLY=0 START_HAND_PRODUCER=0
  export COLLECT_FPS=30 MIN_CAMERAS=3 BACKGROUND_SAVE=0
  export ALLOW_JPEG_FRAME_FILL=0 SYNC_REFERENCE_CAMERA=hand_left MAX_SYNC_DELTA_SEC=0.03
  export TASK_TEXT='Stationary installation check - NOT TRAINING'
  bash start_lerobot_official_collect.sh rgb_check
)
run_check
```

Check the printed robot/domain, output path and all three cameras: `rgbd_head_color, hand_left, hand_right`. **Enter to start, stay still for 5–10 seconds, S to save; wait for durable success, then Q and wait for the shell to return.** Run `run_check` again in the same shell and repeat. The second episode must append. An invalid trial, missing camera or timeout is a failed check: keep logs and debug, do not lower `MIN_CAMERAS` or relax synchronization to pass.

**After the first Q returns, paste this in the same robot shell to start the second recording and repeat Enter, S, Q:**

```bash
run_check
```

**Robot shell, after the second Q has returned:** this check is for the fresh two-episode, 16D, three-RGB acceptance dataset only. It reads the actual Parquet rows and decodes every RGB video, not just file sizes or container frame-count headers. Each camera must match the total saved rows.

```bash
DS="$CHECK_DIR/rgb_check/dataset"
"$LEROBOT_PY" collector_control.py summary --dataset-root "$DS"
"$LEROBOT_PY" collector_control.py sync-report --sync-log "$DS/sync_log.jsonl"
PYTHONOPTIMIZE=0 "$LEROBOT_PY" - "$DS" <<'PY'
import json, sys
from collections import defaultdict
from pathlib import Path
import av
import pyarrow.parquet as pq

root = Path(sys.argv[1])
info = json.loads((root / "meta/info.json").read_text())
assert info["fps"] == 30 and info["total_episodes"] == 2, info["total_episodes"]
for key in ("observation.state", "action"):
    assert info["features"][key]["shape"] == [16], key
indices = defaultdict(list)
for file in sorted((root / "data").rglob("*.parquet")):
    for row in pq.read_table(file, columns=["episode_index", "frame_index"]).to_pylist():
        indices[row["episode_index"]].append(row["frame_index"])
assert set(indices) == {0, 1}, dict(indices)
for episode, frames in indices.items():
    assert frames and sorted(frames) == list(range(len(frames))), episode
total = sum(map(len, indices.values()))
assert total == info["total_frames"], (total, info["total_frames"])
expected = {(ep, i) for ep, rows in indices.items() for i in rows}
seen = set()
with (root / "sync_log.jsonl").open() as stream:
    for line in stream:
        event = json.loads(line)
        assert event.get("event") != "episode_invalidated", event.get("reason")
        if event.get("event") == "frame":
            key = (event["episode_index"], event["frame_index"])
            assert key not in seen and event["anchor_camera"] == "hand_left", key
            seen.add(key)
assert seen == expected, (len(seen), len(expected))
videos = list((root / "videos").rglob("*.mp4"))
for camera in ("rgbd_head_color", "hand_left", "hand_right"):
    key = "observation.images." + camera
    assert key in info["features"], key
    decoded = 0
    for file in (p for p in videos if key in p.relative_to(root).parts):
        with av.open(str(file)) as container:
            decoded += sum(1 for _ in container.decode(video=0))
    assert decoded == total, (camera, decoded, total)
    print(camera, decoded)
print("PASS", {ep: len(rows) for ep, rows in indices.items()})
PY
```

Visually inspect the PNGs under `first_frame/{head_frame,left_frame,right_frame}` and the short videos for correct view, color and handedness. Check the sync report for invalidation. Record hostname, commit, interpreter, camera source, FPS, both row counts and sync results. A short stationary test does not qualify dynamic teleop, sustained full-load recording or DAgger motion. Before using optional depth/EEF/force/tactile, record into a new directory with the intended combination and inspect its fields, offsets and videos; repeat at production duration/load.

**Additional acceptance by intended mode** (use separate non-training directories):

| Mode | Exercise and pass condition |
|---|---|
| Factory VR | With no joint motion, check headset input, countdown, start, save and discard. The saved count increases once for save and not for discard. |
| Subtask | Run a stationary two-stage plan and mark twice with short B; inspect the sidecar for one overall task and ordered segments. Also test an early save with an unmarked tail. |
| DAgger | Start with read-only `--check`; only in an authorized idle window start a no-publish session with `DAGGER_PUBLISH=0`. Check host, Thor, cameras and recording separately. Motion and takeover require independent on-site acceptance. |

## 7. Troubleshooting, network changes and updates

| Symptom | Next check |
|---|---|
| SSH works but no joint packets | Verify physical ID, domain, local DDS and live factory arm publication. Changing the workstation IP does not imply a new ROS domain. |
| Missing camera, slow initialization, invalid trial | Read `$CHECK_DIR/rgb_check/logs/N.record_lerobot_official.log` and `dataset/sync_log.jsonl`; distinguish absent frames, decode errors and excessive skew. Qualify optional accelerators separately. |
| Disk full, writer failure, unknown receipt | Stop starting trials. Preserve logs, staging and journal. Check the actual mount/free space; do not remove locks, retry save blindly or restart services. |
| VR or Thor unreachable on a new network | Use an address reachable from the headset; test the Thor route from the robot. Permit only approved ports on trusted networks. Do not reuse another robot's IP, credentials or control profile. |
| Updating an existing robot | Wait for Q/finalization, record the old SHA, check for writers and local changes. Fetch and inspect before choosing `git merge --ff-only origin/main`. Stop on divergence; do not hard-reset, hot-swap or mirror-delete a data volume. |

Next: [Operation and all four modes](COLLECTOR_USAGE.md) · [Parameter reference](PARAMETER_REFERENCE.md).
