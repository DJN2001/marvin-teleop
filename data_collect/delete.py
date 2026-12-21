"""Delete episodes that are already in the LeRobot dataset, in the lerobot environment (Python 3.12).

    bash scripts/delete_episodes.sh --name cup_v2 --episodes 7          # dataset episode index(es), as in the 「LeRobot」 column
    bash scripts/delete_episodes.sh --name cup_v2 --episodes 3 4 --data-root data

A LeRobot v3 dataset keeps many episodes in one video / parquet file, so an episode cannot be cut out in place. This
writes a new dataset without them (lerobot.datasets.dataset_tools.delete_episodes: data, videos, index and statistics
are rewritten, later episodes move up), checks it, and only then swaps it in. The old dataset is deleted for good
(user 2026-12-19: no backup); if the check fails the old dataset is untouched.

The raw episodes of the deleted ones are removed, and the dataset episode numbers stored in the others' episode.json
are updated. That bookkeeping goes through a journal (raw/<name>/.delete-journal.json) written before the swap, so a
run that died half-way is finished by the next run before anything else happens.
"""
import argparse
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from data_collect.convert import say  # noqa: E402
from data_collect.recorder import episode_dirs, read_episode, write_episode  # noqa: E402

JOURNAL = '.delete-journal.json'


def apply_journal(raw_dir):
    """Finish the raw-episode bookkeeping of a delete run (safe to repeat). Returns True when there was a journal."""
    path = Path(raw_dir)/JOURNAL
    if not path.exists():
        return False
    journal = json.loads(path.read_text(encoding='utf-8'))
    mapping = {int(old): new for old, new in journal['mapping'].items()}
    for name in journal['remove']:
        shutil.rmtree(Path(raw_dir)/name, ignore_errors=True)
    for episode in episode_dirs(raw_dir):
        meta = read_episode(episode)
        done = (meta or {}).get('converted')
        if not done or done.get('journal') == journal['id'] or done.get('episode_index') not in mapping:
            continue
        done['episode_index'] = mapping[done['episode_index']]
        done['journal'] = journal['id']
        write_episode(episode, meta)
    path.unlink()
    return True


def main(argv=None):
    import yaml
    from data_collect.settings import dataset_paths
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', help='dataset name (default: dataset.name in config/collect.yaml)')
    parser.add_argument('--episodes', type=int, nargs='+', required=True, help='dataset episode indices to delete')
    parser.add_argument('--config', type=Path, default=ROOT/'config/collect.yaml')
    parser.add_argument('--data-root', help='override dataset.root (the folder holding raw/ and lerobot/)')
    args = parser.parse_args(argv)
    with open(args.config, encoding='utf-8') as handle:
        settings = yaml.safe_load(handle)
    if args.data_root:
        settings['dataset']['root'] = args.data_root
    raw_dir, root, repo_id = dataset_paths(settings, args.name)
    if not raw_dir.is_dir():
        raise SystemExit(f'没有原始片段目录 {raw_dir}')
    with open(raw_dir/'.convert.lock', 'w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('另一个转换 / 删除正在处理这个数据集，等它结束')
        return delete(raw_dir, root, repo_id, sorted(set(args.episodes)))


def delete(raw_dir, root, repo_id, episodes):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.datasets.dataset_tools import delete_episodes

    if apply_journal(raw_dir):
        say('上次删除没做完的收尾已完成。')
    if not (root/'meta/info.json').exists():
        raise SystemExit(f'{root} 还不是数据集（没有 meta/info.json），没有可删的')
    dataset = LeRobotDataset(repo_id, root=root)
    total, frames = dataset.meta.total_episodes, dataset.meta.total_frames
    bad = [i for i in episodes if not 0 <= i < total]
    if bad:
        raise SystemExit(f'数据集只有 {total} 段（0..{total-1}），没有第 {bad} 段')
    lengths = {i: int(dataset.meta.episodes[i]['length']) for i in episodes}
    removed_frames = sum(lengths.values())
    keep = [i for i in range(total) if i not in episodes]
    mapping = {old: new for new, old in enumerate(keep)}
    say(f'{repo_id}：现有 {total} 段、{frames} 帧；删除第 {episodes} 段（{removed_frames} 帧），留 {len(keep)} 段。')

    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    work = root.parent/f'.{root.name}.new'            # beside the dataset, so the swap is a rename on one filesystem
    old = root.parent/f'.{root.name}.old'
    shutil.rmtree(work, ignore_errors=True)
    shutil.rmtree(old, ignore_errors=True)
    del dataset                                     # nothing of the old dataset stays open while it is moved

    if keep:
        source = LeRobotDataset(repo_id, root=root)
        say('重新生成数据集（视频要重新编码，几十秒到几分钟）…')
        fresh = delete_episodes(source, episodes, output_dir=work, repo_id=repo_id)
        problems = []
        if fresh.meta.total_episodes != len(keep):
            problems.append(f'新数据集有 {fresh.meta.total_episodes} 段，应 {len(keep)} 段')
        if fresh.meta.total_frames != frames-removed_frames:
            problems.append(f'新数据集有 {fresh.meta.total_frames} 帧，应 {frames-removed_frames} 帧')
        for key in fresh.meta.video_keys:
            if not list((work/'videos'/key).rglob('*.mp4')):
                problems.append(f'{key} 没有视频文件')
        # The first and the last frame of the new dataset must load (decodes every camera).
        for index in (0, len(fresh)-1):
            fresh[index]
        if problems:
            shutil.rmtree(work, ignore_errors=True)
            raise SystemExit('新数据集检查没通过，原数据集没动：' + '；'.join(problems))
        del fresh, source

    # Everything is ready: the journal first (it makes the raw-episode bookkeeping repeatable), then the swap.
    raws = {}
    for episode in episode_dirs(raw_dir):
        meta = read_episode(episode)
        done = (meta or {}).get('converted')
        if done and done.get('episode_index') in lengths and Path(done.get('dataset', root)) == root:
            raws[done['episode_index']] = episode.name
    journal = {'id': stamp, 'mapping': {str(old): new for old, new in mapping.items()}, 'remove': sorted(raws.values())}
    (raw_dir/JOURNAL).write_text(json.dumps(journal, ensure_ascii=False), encoding='utf-8')
    root.rename(old)
    if keep:
        work.rename(root)
    shutil.rmtree(old, ignore_errors=True)            # permanent: the deleted episodes are not kept anywhere (user 2026-12-19)
    apply_journal(raw_dir)
    say(f'已永久删除第 {episodes} 段。数据集现在 {len(keep)} 段。')
    if len(raws) != len(episodes):
        say(f'注意：这些段没有对应的原始片段（原始文件夹已不在），只从数据集里删了：{sorted(set(episodes)-set(raws))}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
