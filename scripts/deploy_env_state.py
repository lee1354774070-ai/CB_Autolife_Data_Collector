"""Read deployment receipts without following links or treating a partial Python as ready."""
import json
import os
import stat
import subprocess


PROTECTED = {'base', 'lerobot', 'robot_env', 'robot_env_v3', 'cuda_env'}


def package_access(conda):
    """Read effective Conda configuration (including CONDA_OFFLINE); never probe the network."""
    try:
        raw = subprocess.check_output([str(conda), 'config', '--show', 'offline', '--json'],
                                      text=True, timeout=15)
        offline = json.loads(raw)['offline']
        if type(offline) is bool:
            return 'offline' if offline else 'site'
    except (OSError, KeyError, ValueError, TypeError, subprocess.SubprocessError):
        pass
    raise ValueError('Cannot verify the Conda offline policy; no package operation is authorized.')


def marker_for(prefix):
    return prefix.parent / f'.collector-setup-{prefix.name}.json'


def receipt(prefix):
    path = marker_for(prefix)
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
        return None
    with os.fdopen(fd, 'rb') as stream:
        st = os.fstat(stream.fileno())
        if not stat.S_ISREG(st.st_mode) or st.st_uid != os.geteuid() or st.st_mode & 0o022 or st.st_size > 65536:
            raise ValueError(f'Unsafe install receipt: {path}')
        record = json.load(stream)
    if (not isinstance(record, dict) or record.get('status') not in ('ready', 'installing', 'failed') or
            not isinstance(record.get('spec'), dict) or record['spec'].get('prefix') != str(prefix)):
        raise ValueError(f'Install receipt does not match target: {path}')
    return record


def prefix_id(prefix):
    st = prefix.lstat()
    if not stat.S_ISDIR(st.st_mode) or st.st_uid != os.geteuid():
        raise ValueError(f'Not an owned environment directory: {prefix}')
    return [st.st_dev, st.st_ino]


def private_python(prefix):
    py = prefix / 'bin/python'
    return py.is_file() and py.resolve().is_relative_to(prefix.resolve())


def can_resume(prefix, record):
    # v1 receipts (including 367) did not record when Conda finished creating
    # the environment. An existing Python may itself be an untracked clone file.
    if not os.path.lexists(prefix):
        return record.get('stage') in (None, 'create')
    return (record.get('stage') == 'packages' and not prefix.is_symlink() and
            prefix_id(prefix) == record.get('prefix_id') and private_python(prefix))


def install_target(prefix):
    """Keep ambiguous remnants in place; choose an unused sibling on first install."""
    record = receipt(prefix)
    if not record or record['status'] == 'ready' or can_resume(prefix, record):
        return prefix.name
    for i in range(1, 101):
        name = f'{prefix.name}_retry' + (str(i) if i > 1 else '')
        candidate = prefix.with_name(name)
        past = receipt(candidate)
        if not past and not os.path.lexists(candidate):
            return name
        if (past and past.get('recovery_for') == str(prefix) and
                (past['status'] == 'ready' or can_resume(candidate, past))):
            return name
    raise ValueError('No unused recovery environment name.')
