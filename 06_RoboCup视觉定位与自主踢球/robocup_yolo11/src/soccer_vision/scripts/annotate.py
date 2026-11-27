#!/usr/bin/python3
"""轻量 YOLO 框标注器。0足球，1整座球门，2独立标线段/中圈。"""
import argparse
import cv2
import rospy
from soccer_vision.common import workspace, safe_name, CLASSES, read_labels


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session', required=True)
    a = p.parse_args(rospy.myargv()[1:])
    root = workspace() / 'datasets/raw' / safe_name(a.session)
    files = sorted((root / 'images').glob('*.jpg'))
    if not files:
        raise SystemExit('没有图片：' + str(root))
    (root / 'labels').mkdir(exist_ok=True)
    index, selected, start, boxes = 0, 0, [None], []
    title = 'YOLO labels: 0 ball | 1 goal | 2 field_marking | S save next | U undo | Q quit'
    cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE)
    colors = [(0, 160, 255), (255, 140, 40), (100, 255, 80)]

    def load():
        nonlocal boxes
        image = cv2.imread(str(files[index]))
        h, w = image.shape[:2]
        label = root / 'labels' / (files[index].stem + '.txt')
        boxes = [[int(v[0]), (v[1]-v[3]/2)*w, (v[2]-v[4]/2)*h,
                  (v[1]+v[3]/2)*w, (v[2]+v[4]/2)*h] for v in read_labels(label)] if label.exists() else []
        start[0] = None
        return image

    def mouse(event, x, y, flags, unused):
        h, w = image.shape[:2]
        x, y = max(0, min(w-1, x)), max(0, min(h-1, y))
        if event == cv2.EVENT_LBUTTONDOWN:
            start[0] = (x, y)
        elif event == cv2.EVENT_LBUTTONUP and start[0] is not None:
            x0, y0 = start[0]
            if abs(x-x0) >= 3 and abs(y-y0) >= 3:
                boxes.append([selected, min(x0, x), min(y0, y), max(x0, x), max(y0, y)])
            start[0] = None

    image = load()
    cv2.setMouseCallback(title, mouse)
    print('左键拖框。0/1/2 选类别；U撤销；S保存并下一张；D/A换图(不保存)；Q退出。')
    print('空背景也要按S，产生空txt作为已审核记录。标线：每段直线一个框，中圈整体一个框。')
    while True:
        display = image.copy()
        for cls, x1, y1, x2, y2 in boxes:
            cv2.rectangle(display, (int(x1), int(y1)), (int(x2), int(y2)), colors[cls], 2)
            cv2.putText(display, CLASSES[cls], (int(x1), max(20, int(y1))), 0, 0.5, colors[cls], 1)
        cv2.rectangle(display, (0, 0), (display.shape[1], 28), (0, 0, 0), -1)
        cv2.putText(display, '%d/%d %s [%s]' % (index+1, len(files), files[index].name, CLASSES[selected]),
                    (4, 20), 0, 0.45, (255, 255, 255), 1)
        cv2.imshow(title, display)
        key = cv2.waitKey(30) & 255
        if ord('A') <= key <= ord('Z'):
            key += ord('a')-ord('A')
        if key in [ord('0'), ord('1'), ord('2')]:
            selected = key-ord('0')
        elif key == ord('u') and boxes:
            boxes.pop()
        elif key in [ord('s'), ord('d'), ord('a')]:
            if key == ord('s'):
                h, w = image.shape[:2]
                text = ''.join('%d %.7f %.7f %.7f %.7f\n' % (c, (x1+x2)/2/w, (y1+y2)/2/h, (x2-x1)/w, (y2-y1)/h)
                               for c, x1, y1, x2, y2 in boxes)
                (root / 'labels' / (files[index].stem + '.txt')).write_text(text)
                if index == len(files)-1:
                    print('已保存最后一张。')
                    break
            index = max(0, min(len(files)-1, index+(-1 if key == ord('a') else 1)))
            image = load()
        # Noetic's OpenCV 4.2 GTK backend returns -1 for WND_PROP_VISIBLE
        # even while the window is open. AUTOSIZE is supported by GTK and Qt.
        elif key in [ord('q'), 27] or cv2.getWindowProperty(title, cv2.WND_PROP_AUTOSIZE) < 0:
            break
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
