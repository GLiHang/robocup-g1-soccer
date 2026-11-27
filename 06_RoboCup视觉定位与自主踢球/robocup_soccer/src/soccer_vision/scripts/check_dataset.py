#!/usr/bin/python3
"""检查标注、类别覆盖、图像可读性、重复图像和组间泄漏。"""
import argparse
import hashlib
import json
from collections import Counter
import cv2
import rospy
from soccer_vision.common import workspace, safe_name, read_labels, write_json, CLASSES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name', default='reference')
    a = parser.parse_args(rospy.myargv()[1:])
    root = workspace()/'datasets'/safe_name(a.name)
    report, seen, groups = {}, set(), set()
    manifest = json.loads((root/'split_manifest.json').read_text())
    for split in ['train', 'val', 'test']:
        counts = Counter()
        names = set(manifest['splits'][split]['groups'])
        assert not groups.intersection(names), '数据组泄漏'
        groups.update(names)
        files = sorted((root/'images'/split).glob('*.jpg'))
        assert files, '数据集为空'
        for image in files:
            assert cv2.imread(str(image)) is not None, str(image)
            digest = hashlib.sha256(image.read_bytes()).hexdigest()
            assert digest not in seen, '重复图片：' + str(image)
            seen.add(digest)
            counts.update(int(v[0]) for v in read_labels(root/'labels'/split/(image.stem+'.txt')))
        assert all(counts[i] > 0 for i in range(3)), '缺失类别'
        report[split] = dict(images=len(files), class_boxes={CLASSES[i]: counts[i] for i in range(3)}, groups=len(names))
    write_json(root/'check_report.json', report)
    print(json.dumps(report, indent=2))
    print('检查通过：标注合法、三类齐全、没有重复图片或组间泄漏。')


if __name__ == '__main__':
    main()
