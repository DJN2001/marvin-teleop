"""Raw episodes (data/raw/<name>/) -> LeRobot dataset (data/lerobot/<name>/), in the lerobot environment (Python 3.12).

    bash scripts/convert_dataset.sh                       # the dataset named in config/collect.yaml
    bash scripts/convert_dataset.sh --name cup_v2 --keep-raw-images

Only episodes not converted yet are added (LeRobotDataset.create the first time, .resume after that), in episode
order, through the normal add_frame / save_episode / finalize path, so videos, stats and metadata are LeRobot's own.
Each converted raw episode records which dataset episode it became; a crash between save_episode and that record is
recognised on the next run (the dataset already has the episode) instead of adding it twice.
"""
import argparse
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import shutil
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from data_collect import features  # noqa: E402
from data_collect.recorder import episode_dirs, read_episode, write_episode  # noqa: E402  (cv2 is in both envs)


def say(text):
    print(text, flush=True)


def pending(raw_dir):
    """(path, meta) of raw episodes still to convert, in order; broken ones are reported and skipped."""
    out = []
    for path in episode_dirs(raw_dir):
        meta = read_episode(path)
        if meta is None or not (path/'frames.npz').exists():
            say(f'跳过 {path.name}：没有 episode.json / frames.npz（录制没保存完？）')
            continue
        if meta.get('converted'):
            continue
        out.append((path, meta))
    return out


def check_images(path, meta):
    n = meta['summary']['frames']
    for name in meta['cameras']:
        folder = path/'images'/name
        count = sum(1 for _ in folder.glob('*.png')) if folder.is_dir() else 0
        if count != n:
            return f'{name} 有 {count} 张图，应 {n} 张'
    return None


def load_png(path):
    from PIL import Image
    with Image.open(path) as image:
        return np.asarray(image.convert('RGB'))


def open_dataset(root, repo_id, fps, feature_spec, robot_type, threads):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    if (root/'meta/info.json').exists():
        dataset = LeRobotDataset.resume(repo_id, root=root, image_writer_threads=threads)
        if dataset.fps != fps:
            raise SystemExit(f'数据集 {root} 是 {dataset.fps} fps，这批片段是 {fps} fps；换一个数据集名')
        existing = {k: (v['dtype'], tuple(v['shape'])) for k, v in dataset.meta.features.items()
                    if k in feature_spec}
        wanted = {k: (v['dtype'], tuple(v['shape'])) for k, v in feature_spec.items()}
        if existing != wanted:
            raise SystemExit(f'数据集 {root} 的特征和这批片段不一样（相机或维度变了）：\n  已有 {existing}\n  这批 {wanted}\n换一个数据集名')
        return dataset
    root.parent.mkdir(parents=True, exist_ok=True)
    return LeRobotDataset.create(repo_id, fps, root=root, robot_type=robot_type, features=feature_spec,
                                 use_videos=True, image_writer_threads=threads)


def main(argv=None):
    from data_collect.settings import dataset_paths
    import yaml
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', help='dataset name (default: dataset.name in config/collect.yaml)')
    parser.add_argument('--config', type=Path, default=ROOT/'config/collect.yaml')
    parser.add_argument('--keep-raw-images', action='store_true', help='keep the PNGs after converting')
    parser.add_argument('--data-root', help='override dataset.root (the folder holding raw/ and lerobot/)')
    args = parser.parse_args(argv)
    with open(args.config, encoding='utf-8') as handle:
        settings = yaml.safe_load(handle)
    if args.data_root:
        settings['dataset']['root'] = args.data_root
    raw_dir, root, repo_id = dataset_paths(settings, args.name)
    delete_images = settings['dataset'].get('delete_raw_images_after_convert', False) and not args.keep_raw_images
    if not raw_dir.is_dir():
        raise SystemExit(f'没有原始片段目录 {raw_dir}')
    lock_path = raw_dir/'.convert.lock'
    with open(lock_path, 'w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('另一个转换正在处理这个数据集，等它结束')
        return convert(raw_dir, root, repo_id, settings, delete_images)


def convert(raw_dir, root, repo_id, settings, delete_images):
    todo = pending(raw_dir)
    if not todo:
        say(f'{raw_dir.name}：没有待转换的片段。')
        return 0
    first = todo[0][1]
    fps = int(first['fps'])
    cameras = {name: (c['height'], c['width']) for name, c in first['cameras'].items()}
    spec = features.dataset_features(cameras)
    threads = int(settings.get('image_writer_threads_per_camera', 4))*len(cameras)
    dataset = open_dataset(root, repo_id, fps, spec, first.get('robot_type'), threads)
    done = failed = 0
    try:
        for path, meta in todo:
            if int(meta['fps']) != fps or {n: (c['height'], c['width']) for n, c in meta['cameras'].items()} != cameras:
                say(f'跳过 {path.name}：fps 或相机和这批第一段不同')
                failed += 1
                continue
            # A previous run may have saved this episode and died before recording it here.
            if meta.get('converting') is not None and dataset.meta.total_episodes > meta['converting']:
                meta['converted'] = {'dataset': str(root), 'episode_index': meta['converting'], 'recovered': True}
                write_episode(path, meta)
                say(f'{path.name}：上次已写进数据集第 {meta["converting"]} 段，补记。')
                continue
            problem = check_images(path, meta)
            if problem:
                say(f'跳过 {path.name}：{problem}')
                failed += 1
                continue
            frames = np.load(path/'frames.npz')
            state, action = frames['state'], frames['action']
            n = len(state)
            if state.shape != (n, features.DIM) or action.shape != (n, features.DIM) or n != meta['summary']['frames']:
                say(f'跳过 {path.name}：frames.npz 维度不对 {state.shape} {action.shape}')
                failed += 1
                continue
            index = dataset.meta.total_episodes
            meta['converting'] = index
            write_episode(path, meta)
            began = time.monotonic()
            say(f'{path.name} → 第 {index} 段：{n} 帧，任务「{meta["task"]}」…')
            for i in range(n):
                frame = {'observation.state': state[i].astype(np.float32), 'action': action[i].astype(np.float32),
                         'task': meta['task']}
                for name in cameras:
                    frame[f'observation.images.{name}'] = load_png(path/'images'/name/f'{i:06d}.png')
                dataset.add_frame(frame)
            dataset.save_episode()
            if dataset.meta.total_episodes != index+1:
                raise RuntimeError(f'保存后数据集有 {dataset.meta.total_episodes} 段，应 {index+1} 段')
            meta.pop('converting', None)
            meta['converted'] = {'dataset': str(root), 'repo_id': repo_id, 'episode_index': index,
                                 'at_utc': datetime.now(timezone.utc).isoformat()}
            write_episode(path, meta)
            if delete_images:
                shutil.rmtree(path/'images', ignore_errors=True)
                meta['converted']['raw_images_deleted'] = True
                write_episode(path, meta)
            done += 1
            say(f'{path.name} 完成，用时 {time.monotonic()-began:.1f} s' + ('，原始 PNG 已删除' if delete_images else ''))
    finally:
        dataset.finalize()
    say(f'数据集 {root}（{repo_id}）：本次加入 {done} 段，跳过 {failed} 段；共 {dataset.meta.total_episodes} 段、'
        f'{dataset.meta.total_frames} 帧。')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
