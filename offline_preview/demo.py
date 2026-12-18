"""Build repeatable offline playback and logs from mock or JSONL input."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time

import numpy as np

from .control import ControllerFrame, OfflineController
from .model import ROOT, NeroModel, load_config
from .scenarios import SCENARIOS, records


def replay(source, config):
    controller = OfflineController(NeroModel(config), config)
    output = []
    for record in source:
        frame = None if record.get('controller') is None else ControllerFrame(**record['controller'])
        now = float(record['time_s'])
        result = controller.step(frame, now)
        result.update(time_s=now, input=None if frame is None else asdict(frame))
        output.append(result)
    return output


def run(config, only=None, replay_path=None, output=None):
    destination = Path(output or ROOT / 'artifacts')
    destination.mkdir(parents=True, exist_ok=True)
    names = [only] if only else list(SCENARIOS)
    if replay_path:
        names = ['replay']
    scenarios = []
    started = time.perf_counter()
    for name in names:
        if replay_path:
            source = [json.loads(line) for line in Path(replay_path).read_text().splitlines() if line.strip()]
        else:
            source = list(records(name))
        trace = replay(source, config)
        if not trace:
            raise ValueError('Replay must contain at least one input record')
        label = '导入记录回放' if name == 'replay' else SCENARIOS[name]
        (destination / f'{name}-input.jsonl').write_text(
            '\n'.join(json.dumps(row, ensure_ascii=False, allow_nan=False) for row in source)+'\n')
        (destination / f'{name}-trace.jsonl').write_text(
            '\n'.join(json.dumps(row, ensure_ascii=False, allow_nan=False) for row in trace)+'\n')
        # Small browser data; full precision remains in trace.jsonl.
        display = []
        sampled = trace[::2]
        if sampled[-1] is not trace[-1]:
            sampled.append(trace[-1])
        def rounded(value):
            if isinstance(value, float):
                return round(value, 5)
            if isinstance(value, list):
                return [rounded(item) for item in value]
            return value
        for row in sampled:
            compact = {k:row[k] for k in ('time_s','state','reason','q_deg','flange_m','target_m','links_m','gripper_preview')}
            compact['hand_m'] = row['input']['position'] if row['input'] else None
            compact['grip'] = row['input']['grip'] if row['input'] else None
            display.append({key:rounded(value) for key,value in compact.items()})
        scenarios.append({'id':name,'label':label,'frames':display})
    model = NeroModel(config)
    data = {'scenarios':scenarios, 'config':config,
            'home_links_m':[t[:3,3].tolist() for t in model.chain(model.home)]}
    encoded = json.dumps(data, ensure_ascii=False, separators=(',',':'), allow_nan=False)
    # JSON stays inert; escape HTML parser delimiters before placing it in a script block.
    encoded = encoded.replace('<','\\u003c').replace('>','\\u003e').replace('&','\\u0026')
    fragment = (ROOT / 'templates/preview.html').read_text().replace('__TRACE_DATA__',encoded)
    (destination / 'nero-offline-preview.html').write_text(fragment, encoding='utf-8')
    standalone = (ROOT / 'templates/page.html').read_text().replace('__PREVIEW__',fragment)
    (destination / 'index.html').write_text(standalone, encoding='utf-8')
    summary = {'mode':'offline_only','scenarios':{},'hardware_commands_sent':0}
    for scenario in scenarios:
        frames = scenario['frames']
        summary['scenarios'][scenario['id']] = {
            'frames':len(frames), 'states':sorted({f['state'] for f in frames}),
            'final_state':frames[-1]['state'],
            'max_flange_displacement_m':float(max(np.linalg.norm(np.array(f['flange_m'])-frames[0]['flange_m']) for f in frames)),
        }
    summary['compute_time_s'] = round(time.perf_counter()-started,3)
    (destination / 'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(summary,ensure_ascii=False,indent=2))
    print('Preview:',destination / 'index.html')
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--scenario', choices=list(SCENARIOS))
    parser.add_argument('--replay', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.scenario and args.replay:
        parser.error('Choose either a generated scenario or a recorded input')
    run(load_config(args.config), args.scenario, args.replay, args.output)


if __name__ == '__main__':
    main()
