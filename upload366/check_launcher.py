"""Exercise the actual preflight fragment with a fake service, without ROS."""
import os
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
source = (root / 'start_lerobot_official_collect.sh').read_text()
fragment = source[source.index('AFTERQ_READY=0'):source.index('mkdir -p "${BASE_DIR}"')]
with tempfile.TemporaryDirectory() as tmp:
    home = Path(tmp)
    raw = home / 'robot_workspace/shared/raw-tools/upload-raw'
    raw.parent.mkdir(parents=True)
    def check(expected, name='test_347_trial', **opts):
        env = dict(HOME=tmp, SCRIPT_DIR=str(root), ROBOT_ID='347',
                   OUTPUT_BASE_DIR=tmp+'/collector_data', TASK_NAME=name,
                   BASE_DIR=tmp+'/collector_data/'+name)
        env.update(opts)
        script = '''set -eu
timeout() { [[ "$4" == "$SCRIPT_DIR/upload366/afterq366.py" && "$5" == arm && "$6" == "$TASK_NAME" ]] && return "${MOCK_RC:-0}"; return 9; }
''' + fragment + '\necho "$AFTERQ_READY"'
        result = subprocess.run(['/bin/bash','-c',script], env=env, text=True,
                                check=True, capture_output=True)
        assert result.stdout.splitlines()[-1] == str(expected), result

    check(0)
    raw.touch()
    check(1)
    check(1, 'hotel_scene_dataset_261230_sample')
    check(1, 'test_366_trial', ROBOT_ID='366')
    check(0, 'test_366_trial')
    check(0, _COLLECTOR_DAGGER_RECORDING='1')
    check(0, AUTO_UPLOAD='0')
    check(0, MOCK_RC='1')
    check(0, OUTPUT_BASE_DIR=tmp)
    (home / 'collector_data/test_347_trial').mkdir(parents=True)
    check(0)
print('PASS launcher preflight')
