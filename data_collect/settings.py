"""config/collect.yaml plus the camera serial bindings the GUI writes (config/camera_serials.json)."""
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'config/collect.yaml'
SERIALS = ROOT/'config/camera_serials.json'
CONTROLS = ROOT/'config/camera_controls.json'      # exposure settings the GUI sliders write ({camera: {auto, exposure, gain}})


def load(path=CONFIG, serials_path=SERIALS, controls_path=CONTROLS):
    with open(path, encoding='utf-8') as handle:
        settings = yaml.safe_load(handle)
    serials = read_serials(serials_path)
    controls = read_serials(controls_path)             # same tiny json reader
    for name, spec in settings['cameras'].items():
        if not spec.get('serial') and serials.get(name):
            spec['serial'] = serials[name]
        if controls.get(name) and not spec.get('controls'):
            spec['controls'] = dict(controls[name])
    return settings


def read_serials(path=SERIALS):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError:
        return {}


def save_serials(bindings, path=SERIALS):
    path = Path(path)
    temporary = path.with_name(f'.{path.name}.tmp')
    temporary.write_text(json.dumps(bindings, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    temporary.replace(path)


def save_controls(controls, path=CONTROLS):
    save_serials(controls, path)


def dataset_paths(settings, name=None):
    """(raw episodes dir, LeRobot dataset root, repo_id) for the dataset name (default: the configured one)."""
    d = settings['dataset']
    name = name or d['name']
    base = Path(d['root'])
    base = base if base.is_absolute() else ROOT/base
    return base/'raw'/name, base/'lerobot'/name, f"{d['repo_owner']}/{name}"
