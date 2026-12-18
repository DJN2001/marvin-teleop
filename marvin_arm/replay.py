"""Build a browser replay of a Marvin drive trace (artifacts/marvin/drive-*.jsonl). Opens no device.

  python -m marvin_arm.replay                  # newest trace -> artifacts/marvin/replay.html
  python -m marvin_arm.replay --trace FILE --out FILE.html

The page reuses the offline preview template (written for a seven-joint arm), drawing the seven joint
frames from the arm base to the flange and the controller-mapped target ring. The base frame is the
arm's DH base: for the right arm X forward, Y up, Z out to the right (Tianji IMU slides); confirm the
direction on the real arm with a slow Cartesian jog in MarvinPlatform.
"""
import argparse
import json
import math
from pathlib import Path

from .model import MarvinModel
from .sdk import ROOT

MAX_FRAMES = 1500
ROW_KEYS = ('time_s', 'state', 'reason', 'q_deg', 'flange_m', 'target_m', 'links_m')


def latest_trace():
    traces = sorted((ROOT/'artifacts/marvin').glob('drive-*.jsonl'), key=lambda path: path.stat().st_mtime)
    if not traces:
        raise FileNotFoundError('artifacts/marvin 下没有 drive-*.jsonl；先运行 bash scripts/run_marvin.sh 生成轨迹')
    return traces[-1]


def swap(text, old, new):
    """Replace one fragment of the shared template, failing loudly if the template changed."""
    if old not in text:
        raise ValueError(f'preview template no longer contains {old!r}; update marvin_arm/replay.py')
    return text.replace(old, new)


def rounded(value):
    if isinstance(value, float):
        return round(value, 5)
    if isinstance(value, list):
        return [rounded(item) for item in value]
    return value


def frames_from(trace_path):
    rows = [json.loads(line) for line in Path(trace_path).read_text(encoding='utf-8').splitlines() if line.strip()]
    if not rows:
        raise ValueError(f'{trace_path} 是空的')
    missing = [key for key in ROW_KEYS if key not in rows[0]]
    if missing:
        raise ValueError(f'{trace_path} 缺少字段 {missing}；它不是 marvin_arm.drive 的轨迹')
    step = math.ceil(len(rows)/MAX_FRAMES)
    chosen = rows[::step]
    if chosen[-1] is not rows[-1]:
        chosen.append(rows[-1])
    frames = []
    for row in chosen:
        frame = {key: row[key] for key in ROW_KEYS}
        if frame['target_m'] is None:  # no mapped target in some states; the page needs a point to draw
            frame['target_m'] = frame['flange_m']
        # The drive trace has no controller sample or gripper; the template needs the keys present.
        frame.update(grip=None, gripper_preview=row.get('gripper_preview'), hand_m=None)
        frames.append({key: rounded(value) for key, value in frame.items()})
    return frames


def build(trace_path, out_path, model=None):
    model = model or MarvinModel()
    frames = frames_from(trace_path)
    data = {'scenarios': [{'id': 'drive', 'label': Path(trace_path).name, 'frames': frames}],
            'home_links_m': [t[:3, 3].tolist() for t in model.chain(model.home)]}
    encoded = json.dumps(data, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    # JSON stays inert; escape HTML parser delimiters before placing it in a script block.
    encoded = encoded.replace('<', '\\u003c').replace('>', '\\u003e').replace('&', '\\u0026')
    view = (ROOT/'templates/preview.html').read_text(encoding='utf-8')
    for old, new in (
            ('PICO 新机械臂工程 · 旧模型参考预览', 'PICO · Marvin 右臂轨迹回放'),
            ('离线预览 · 无硬件指令', '回放 · 无硬件指令'),
            ('NERO 七关节运动学骨架和末端目标，无碰撞外形模型', 'Marvin 七关节运动学骨架和末端目标，无碰撞外形模型'),
            ('模拟机械臂', '机械臂指令姿态'),
            ('基座坐标：X 前 · Y 左 · Z 上（m）', '基座坐标 X前 · Y上 · Z向右外侧（m），原点在右肩基座'),
            ('LATCHED:\'已暂停，需重新握持\'}', 'LATCHED:\'已暂停，需重新握持\',HOMING:\'回位中\',HOME_SETTLE:\'回位收敛\',ERROR:\'错误\'}'),
            # Marvin M6S reaches 0.87 m from the base frame origin; the NERO view was scaled for 0.72 m.
            ('(height-70)/0.72', '(height-70)/1.1')):
        view = swap(view, old, new)
    view = swap(view, '__TRACE_DATA__', encoded)
    page = (ROOT/'templates/page.html').read_text(encoding='utf-8')
    page = swap(page, 'PICO 新机械臂工程 · 离线参考预览', 'PICO · Marvin 右臂轨迹回放')
    page = swap(page, '旧 NERO 模型仅用于离线参考预览。新机械臂型号与参数尚未配置。模拟输入 · 控制点为末端安装面 · 无硬件输出。',
                'Marvin M6S CCS-696 DH 模型回放；控制点为法兰中心（J7 之后）；只读取轨迹文件，不连接任何设备。')
    page = swap(page, '__PREVIEW__', view)
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(page, encoding='utf-8')
    return out_path, len(frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--trace', type=Path, help='drive trace; default is the newest artifacts/marvin/drive-*.jsonl')
    parser.add_argument('--out', type=Path, default=ROOT/'artifacts/marvin/replay.html')
    args = parser.parse_args()
    trace = args.trace or latest_trace()
    out, count = build(trace, args.out)
    print(f'轨迹 {trace}\n回放页面（{count} 帧）：{out}\n在浏览器中打开该文件；点“播放”，拖动进度条可逐帧查看。')


if __name__ == '__main__':
    main()
