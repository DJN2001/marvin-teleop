"""Load the Marvin profile, and the vendored Tianji SDK on demand, without constructing a robot object."""
import hashlib
import importlib.util
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HARDWARE_PATH = ROOT / 'config/marvin.json'


class SdkNotProvided(RuntimeError):
    """The Marvin SDK is missing from vendor/ or config/marvin.json has no sdk section."""


def load_profile(hardware_path=None, settings_path=None):
    from .settings import load_settings, merge_profile
    hardware = json.loads(Path(hardware_path or HARDWARE_PATH).read_text(encoding='utf-8'))
    return merge_profile(hardware, load_settings(settings_path))


def _sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def sdk_paths(profile=None):
    profile = profile or load_profile()
    sdk = profile.get('sdk') or {}
    if not sdk.get('directory') or not sdk.get('module') or not sdk.get('library'):
        raise SdkNotProvided('Marvin SDK 尚未接入：请填写 config/marvin.json 的 sdk.directory/module/library')
    directory = (ROOT / sdk['directory']).resolve()
    return directory / sdk['module'], directory / sdk['library']


def load_sdk(profile=None):
    """Import the vendored fx_robot.py after checking the SHA-256 of it and of libMarvinSDK.so.

    fx_robot.py loads libMarvinSDK.so from its own directory, so both files are checked together.
    A different build may change struct layouts (DCSS) or the UDP protocol that
    marvin_arm/robot.py relies on, and the SDK 100343xxx only talks to controller systems >= 100343.
    The module is loaded by path (not through sys.path) and registered under its own name only.
    """
    profile = profile or load_profile()
    module_path, library = sdk_paths(profile)
    for path, key in ((module_path, 'module_sha256'), (library, 'library_sha256')):
        if not path.is_file():
            raise FileNotFoundError(f'Marvin SDK 文件不存在：{path}')
        expected = (profile['sdk'].get(key) or '').lower()
        if expected and _sha256(path) != expected:
            raise RuntimeError(f'Marvin SDK SHA-256 不一致：{path.name} 期望 {expected}，实际 {_sha256(path)}')
    spec = importlib.util.spec_from_file_location('marvin_fx_robot', module_path)
    module = importlib.util.module_from_spec(spec)
    sys.modules['marvin_fx_robot'] = module
    spec.loader.exec_module(module)
    return module
