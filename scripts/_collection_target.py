"""Small preflight/exec helper sent over authenticated SSH; never installs anything."""
import json
import os
from pathlib import Path
import pwd
import re
import socket
import subprocess
import sys

MODES = ('keyboard', 'vr', 'subtask', 'dagger')
FLAGS = ('WITH_HEAD', 'WITH_UPPER_WAIST', 'WITH_WAIST', 'WITH_DEPTH', 'WITH_EEF_STATE',
         'WITH_EEF_ACTION', 'WITH_FORCE', 'WITH_TACTILE', 'VR_SPEECH', 'BACKGROUND_SAVE')
OPTIONS = (*FLAGS, 'COLLECT_FPS')
SITE_EXTRA = (*OPTIONS, 'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI', 'COLLECT_CYCLONEDDS_URI', 'VR_INPUT_TOPIC')


def validate(mode, dataset, task, stages, options):
    def label(s):
        return isinstance(s, str) and bool(s.strip()) and s.isprintable() and len(s) <= 512

    if mode not in MODES or not label(dataset) or dataset.startswith(('.', '-')) or '/' in dataset or len(dataset.encode()) > 200:
        raise ValueError('Select a supported mode and a single visible dataset directory name (not a path).')
    if not label(task) or not isinstance(stages, list) or not all(label(s) for s in stages):
        raise ValueError('Task and subtask names must be nonempty single lines (up to 512 characters).')
    if (mode == 'subtask') != bool(stages):
        raise ValueError('Supply a nonempty ordered subtask plan for subtask mode only.')
    for key, value in options.items():
        if key == 'COLLECT_FPS' and re.fullmatch('[1-9][0-9]{0,2}', value):
            continue
        if key not in FLAGS or value not in ('0', '1'):
            raise ValueError(f'Invalid setting: {key} (see --help).')
    if options.get('WITH_UPPER_WAIST') == options.get('WITH_WAIST') == '1':
        raise ValueError('Choose upper waist or full waist, not both.')


def check_idle():
    # The resident DAgger *host* is expected and is not a recording session.
    names = {'record_lerobot_official.py', 'start_lerobot_official_collect.sh', 'vr_collector_control.py',
             'dagger.session', 'background_saves.py'}
    for f in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = f.read_bytes().split(b'\0')[:6]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if any(os.path.basename(os.fsdecode(a)) in names for a in args):
            raise ValueError(f'Another collection process is active (PID {f.parent.name}); nothing started.')


def inspect_target(user):
    root = Path.home() / 'CB_Autolife_Data_Collector'
    if not all((root / p).is_file() for p in ('start_lerobot_official_collect.sh', 'scripts/deploy_site.py',
                                               'scripts/source_ros_env.sh')):
        raise ValueError('Collector installation not found. Run scripts/deploy_collector.py first.')
    sys.path.insert(0, str(root / 'scripts'))
    from deploy_site import SETTINGS, site
    values, digest = site(Path.home() / SETTINGS, SITE_EXTRA)
    host = socket.gethostname()
    suffix = re.search(r'-(\d+)$', host.split('.')[0])
    rid = values.get('ROBOT_ID', '')
    domain = values.get('ROS_DOMAIN_ID', '')
    output = Path(values.get('OUTPUT_BASE_DIR', ''))
    if pwd.getpwuid(os.getuid()).pw_name != user or os.getuid() == 0:
        raise ValueError('SSH account does not match the intended non-root user.')
    if (not digest or not re.fullmatch('[1-9][0-9]*', rid) or (suffix and suffix[1] != rid)
            or values.get('ROBOT_TYPE') not in ('autolife_s2', 'autolife_s3')
            or not re.fullmatch('0|[1-9][0-9]{0,2}', domain) or int(domain) > 232):
        raise ValueError('Missing or inconsistent robot ID, chassis or ROS domain in the deployed site.env.')
    if not output.is_absolute() or not output.is_dir() or not os.access(output, os.W_OK | os.X_OK):
        raise ValueError('Configured recording parent is missing or not writable; check the robot storage.')
    revision = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
    check_idle()
    return root, values, dict(host=host, user=user, id=rid, model=values['ROBOT_TYPE'], domain=domain,
                              output=str(output.resolve()), revision=revision, site_digest=digest,
                              defaults={k: values[k] for k in OPTIONS if k in values})


def main(phase, request):
    root, site, target = inspect_target(request['user'])
    if phase == 'inspect':
        print(json.dumps(target))
        return
    if phase != 'start' or target != request['target']:
        raise ValueError('Robot identity, site or release changed since the preview. Review a new plan.')
    mode, dataset, task, stages, options = (request[k] for k in ('mode', 'dataset', 'task', 'stages', 'options'))
    validate(mode, dataset, task, stages, {**target['defaults'], **options})
    token = request['launch_id']
    if not re.fullmatch('[0-9a-f]{32}', token):
        raise ValueError('Invalid launch ID.')
    if mode == 'dagger' and not (root / 'dagger/session.py').is_file():
        raise ValueError('This robot lacks the resident gateway version of DAgger; upgrade before using it.')
    os.chdir(root)
    os.environ.update(ROBOT_ID=target['id'], ROS_DOMAIN_ID=target['domain'])
    settings = site.copy()  # Restore reviewed site overrides after sourcing ROS.
    settings.update(options, COLLECTOR_MODE=mode, TASK_TEXT=task, SUBTASKS_JSON=json.dumps(stages),
                    ACTION_MODE='joint' if mode == 'dagger' else 'status_target', COLLECTOR_PC_RUN=token)
    # Operator text is an argv element, never shell source. Keep this SSH PTY
    # as the official launcher's stdin, including for the DAgger outer session.
    os.execvp('bash', ['bash', '-c',
              'set -e; unset VR_CONTROL _COLLECTOR_DAGGER_RECORDING; source scripts/source_ros_env.sh; exec env "$@"',
              'collector-terminal', *(f'{k}={v}' for k, v in settings.items()),
              'bash', 'start_lerobot_official_collect.sh', dataset])


if __name__ == '__main__':
    try:
        main(sys.argv[1], json.loads(sys.argv[2]))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f'Collection not started: {exc}')
