#!/usr/bin/python3
"""整组划分，双相机同一位姿、相邻手工采样不会跨训练/验证/测试集。"""
import argparse
import hashlib
import json
import random
import shutil
from collections import Counter, defaultdict
import rospy
import yaml
from soccer_vision.common import workspace, safe_name, CLASSES, read_labels, write_json


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sessions', nargs='+', required=True)
    p.add_argument('--train-only-sessions', nargs='*', default=[], help='补充困难负样本，只加训练集，保持原验证/测试组不变')
    p.add_argument('--name', default='soccer')
    p.add_argument('--seed', type=int, default=17)
    a = p.parse_args(rospy.myargv()[1:])
    groups, seen = defaultdict(list), set()
    if set(a.sessions).intersection(a.train_only_sessions):
        p.error('普通组和仅训练组不能重名')
    train_only = set()
    for session in a.sessions + a.train_only_sessions:
        source = workspace() / 'datasets/raw' / safe_name(session)
        manifest = {v['file']: v for v in (json.loads(line) for line in (source/'manifest.jsonl').read_text().splitlines())}
        for image in sorted((source/'images').glob('*.jpg')):
            label = source/'labels'/(image.stem+'.txt')
            if not label.exists():
                raise SystemExit('未完成标注，背景图也应保存空txt：' + str(label))
            labels = read_labels(label)
            digest = hashlib.sha256(image.read_bytes()).hexdigest()
            if digest in seen:
                raise SystemExit('存在重复图片，请先去重：' + str(image))
            seen.add(digest)
            group = session + ':' + str(manifest[image.name]['group'])
            groups[group].append((session, image, label, labels))
            if session in a.train_only_sessions:
                train_only.add(group)
    if len(set(groups)-train_only) < 3:
        raise SystemExit('至少需要3组独立数据；手动采集请分3个不同session采集不同位置/方向。')
    keys = sorted(set(groups)-train_only)
    random.Random(a.seed).shuffle(keys)
    ntest = max(1, round(len(keys)*0.15))
    nval = max(1, round(len(keys)*0.15))
    assigned = {'test': keys[:ntest], 'val': keys[ntest:ntest+nval], 'train': keys[ntest+nval:]}
    assigned['train'].extend(sorted(train_only))
    # Validate coverage before creating output, so a failed attempt leaves no half dataset.
    for split, names in assigned.items():
        counts = Counter(int(v[0]) for name in names for item in groups[name] for v in item[3])
        if any(counts[i] == 0 for i in range(len(CLASSES))):
            raise SystemExit('%s 缺类别；每次采集应覆盖足球/球门/标线，补数据或调整 --seed。计数：%s' % (split, counts))
    target = workspace()/'datasets'/safe_name(a.name)
    target.mkdir(parents=True, exist_ok=False)
    report = {'seed': a.seed, 'classes': CLASSES, 'splits': {}}
    for split, names in assigned.items():
        for folder in ['images', 'labels']:
            (target/folder/split).mkdir(parents=True)
        counts, images = Counter(), []
        for name in names:
            for session, image, label, labels in groups[name]:
                stem = session+'__'+image.stem
                shutil.copy2(image, target/'images'/split/(stem+'.jpg'))
                shutil.copy2(label, target/'labels'/split/(stem+'.txt'))
                images.append(stem)
                counts.update(int(v[0]) for v in labels)
        report['splits'][split] = dict(groups=names, images=len(images), class_boxes=dict(counts))
    (target/'data.yaml').write_text(yaml.safe_dump(dict(train='images/train', val='images/val', test='images/test', names=dict(enumerate(CLASSES)))))
    write_json(target/'split_manifest.json', report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print('数据集：', target/'data.yaml')


if __name__ == '__main__':
    main()
