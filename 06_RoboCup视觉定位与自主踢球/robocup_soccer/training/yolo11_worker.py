"""YOLO11 原生 Ultralytics API。此进程不导入 rospy 或 cv_bridge。"""
import argparse
import base64
import contextlib
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=['train', 'val', 'predict', 'export', 'serve'])
    p.add_argument('--data', default='datasets/reference/data.yaml')
    p.add_argument('--weights')
    p.add_argument('--source', default='media/predict.mp4')
    p.add_argument('--epochs', type=int, default=80)
    p.add_argument('--batch', type=int, default=16)
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--device', default='auto')
    p.add_argument('--name', default='run1')
    p.add_argument('--split', choices=['val', 'test'], default='test')
    p.add_argument('--confidence', type=float, default=.35)
    p.add_argument('--resume', action='store_true')
    a = p.parse_args()
    # Keep IPC stdout strictly JSON. Normal training still logs to the terminal.
    original_stdout = sys.stdout
    if a.mode == 'serve':
        sys.stdout = sys.stderr
    import torch
    import yaml
    from ultralytics import YOLO
    torch.set_num_threads(4)
    device = ('0' if torch.cuda.is_available() else 'cpu') if a.device == 'auto' else a.device
    default = 'yolo11n.pt' if a.mode == 'train' else 'reference_best.pt'
    weights = ROOT / (a.weights or ('training/weights/'+default))
    if not weights.is_file():
        raise FileNotFoundError('权重不存在，请先配置环境/训练：' + str(weights))
    model = YOLO(str(weights))
    if a.mode in ['train', 'val']:
        source = ROOT/a.data
        dataset = yaml.safe_load(source.read_text())
        dataset['path'] = str(source.parent.resolve())
        # Unique per command; concurrent runs do not rewrite another run's YAML.
        resolved = ROOT/'training'/('resolved_%s.yaml' % os.getpid())
        resolved.write_text(yaml.safe_dump(dataset))
        try:
            project = ROOT/'training'/('runs' if a.mode == 'train' else 'evaluation')
            if (project/a.name).exists() and not a.resume:
                raise FileExistsError('实验名称已使用，请换 --name，避免误用旧模型：' + str(project/a.name))
            if a.mode == 'train':
                model.train(data=str(resolved), epochs=a.epochs, batch=a.batch, imgsz=a.imgsz, device=device,
                            project=str(project), name=a.name, exist_ok=a.resume, resume=a.resume,
                            seed=17, deterministic=True, workers=2, amp=False, plots=True, patience=30,
                            degrees=8, translate=.12, scale=.35, fliplr=.5, mosaic=1, close_mosaic=10)
            else:
                result = model.val(data=str(resolved), split=a.split, device=device, imgsz=a.imgsz,
                                   project=str(project), name=a.name, plots=True, workers=2)
                metrics = dict(result.results_dict)
                metrics['per_class'] = {model.names[int(cls)]: dict(precision=float(result.box.p[i]),
                    recall=float(result.box.r[i]), mAP50=float(result.box.ap50[i]), mAP50_95=float(result.box.ap[i]))
                    for i, cls in enumerate(result.box.ap_class_index)}
                (Path(result.save_dir)/'metrics.json').write_text(json.dumps(metrics, indent=2))
        finally:
            resolved.unlink(missing_ok=True)
    elif a.mode == 'predict':
        result = ROOT/'training/predictions'/a.name
        if result.exists():
            raise FileExistsError('预测名称已使用，请换 --name：' + str(result))
        for _ in model.predict(source=str(ROOT/a.source), device=device, conf=a.confidence,
                               imgsz=a.imgsz, project=str(result.parent), name=result.name,
                               save=True, save_txt=True, save_conf=True, stream=True):
            pass
    elif a.mode == 'export':
        model.export(format='onnx', imgsz=a.imgsz, opset=12, simplify=False, dynamic=False, device='cpu')
    else:
        import cv2
        import numpy as np
        names = [model.names[i] for i in sorted(model.names)]
        # Warm-up before signalling READY.
        model.predict(np.zeros((480, 640, 3), dtype=np.uint8), imgsz=a.imgsz, device=device, verbose=False)
        original_stdout.write(json.dumps({'ready': True, 'names': names, 'device': device})+'\n')
        original_stdout.flush()
        for line in sys.stdin:
            req = json.loads(line)
            frame = cv2.imdecode(np.frombuffer(base64.b64decode(req['image']), dtype=np.uint8), cv2.IMREAD_COLOR)
            result = model.predict(frame, imgsz=a.imgsz, device=device, conf=a.confidence, verbose=False)[0]
            objects = [dict(class_id=int(box.cls.item()), class_name=model.names[int(box.cls.item())],
                            confidence=float(box.conf.item()), xyxy=box.xyxy[0].tolist()) for box in result.boxes]
            ok, jpg = cv2.imencode('.jpg', result.plot())
            original_stdout.write(json.dumps(dict(objects=objects, image=base64.b64encode(jpg).decode()))+'\n')
            original_stdout.flush()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except BrokenPipeError:
        raise SystemExit(0)
