#!/usr/bin/python3
"""原生 ROS 入口；深度学习独立使用 .venv，不污染 ROS Python。"""
import os
import sys
from pathlib import Path
import rospkg
import rospy
root = Path(rospkg.RosPack().get_path('soccer_training')).parent.parent
python = root / '.venv/bin/python'
if not python.exists():
    raise SystemExit('请先运行 rosrun soccer_training setup_environment.py')
env = os.environ.copy()
env.pop('PYTHONPATH', None)
os.execve(str(python), [str(python), str(root/'training/yolo11_worker.py'), 'predict'] + rospy.myargv()[1:], env)
