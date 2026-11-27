#!/usr/bin/python3
"""准备独立 Python 3.10/3.11 训练环境。"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import shutil
import rospkg
import rospy


def resolve_python(python_path=None, conda_env=None):
    if conda_env:
        conda = shutil.which('conda') or os.environ.get('CONDA_EXE')
        if not conda:
            raise SystemExit('找不到 conda；请安装 Miniconda，或使用 --python 指定 Python 3.10/3.11 解释器。')
        env = os.environ.copy()
        env.pop('PYTHONPATH', None)
        return subprocess.check_output([conda, 'run', '-n', conda_env, 'python', '-c',
                                        'import sys; print(sys.executable)'], env=env, text=True).strip()
    resolved = shutil.which(python_path) if python_path else None
    if not resolved:
        raise SystemExit('解释器不存在：%s。请使用此电脑上的 Python 3.10/3.11 路径。' % python_path)
    return resolved


def main():
    p = argparse.ArgumentParser(description=__doc__)
    interpreter = p.add_mutually_exclusive_group(required=True)
    interpreter.add_argument('--python', help='此电脑上的 Python3.10/3.11 解释器路径')
    interpreter.add_argument('--conda-env', help='已有 Python3.10/3.11 conda 环境名称')
    p.add_argument('--device', choices=['cuda', 'cpu'], default='cuda')
    p.add_argument('--reuse-site-packages', action='store_true', help='仅用于已有匹配GPU的torch环境')
    a = p.parse_args(rospy.myargv()[1:])
    base_python = resolve_python(a.python, a.conda_env)
    root = Path(rospkg.RosPack().get_path('soccer_training')).parent.parent
    env = os.environ.copy()
    env.pop('PYTHONPATH', None)
    version = subprocess.check_output([base_python, '-c', 'import sys; print(sys.version_info.major*100+sys.version_info.minor)'], env=env, text=True)
    if int(version) < 310:
        raise SystemExit('请使用Python3.10或3.11；不要使用Noetic的系统Python3.8安装训练依赖')
    args = [base_python, '-m', 'venv'] + (['--system-site-packages'] if a.reuse_site_packages else []) + [str(root/'.venv')]
    subprocess.check_call(args, env=env)
    python = str(root/'.venv/bin/python')
    if not a.reuse_site_packages:
        subprocess.check_call([python, '-m', 'pip', 'install', 'torch==2.7.0', 'torchvision==0.22.0',
                               '--index-url', 'https://download.pytorch.org/whl/' + ('cu128' if a.device == 'cuda' else 'cpu')], env=env)
    subprocess.check_call([python, '-m', 'pip', 'install', '-r', str(root/'training/requirements.txt')], env=env)
    weights = root/'training/weights/yolo11n.pt'
    if not weights.exists():
        import urllib.request
        weights.parent.mkdir(parents=True, exist_ok=True)
        tmp = weights.with_suffix('.download')
        urllib.request.urlretrieve('https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt', str(tmp))
        tmp.replace(weights)
    print('独立训练环境准备完成：', python)


if __name__ == '__main__':
    main()
