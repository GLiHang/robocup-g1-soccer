#!/usr/bin/python3
"""Generate the operation manual PDF."""
from pathlib import Path
import textwrap
from xml.sax.saxutils import escape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, PageBreak, Flowable, Table, TableStyle, KeepTogether
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4

ROOT = Path(__file__).resolve().parent.parent
pdfmetrics.registerFont(TTFont('CJK', '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf'))
pdfmetrics.registerFont(TTFont('Latin', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'))
pdfmetrics.registerFont(TTFont('LatinBold', '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'))
pdfmetrics.registerFont(TTFont('Mono', '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'))


def rich(text):
    runs, current, last = [], '', None
    for char in text:
        font = 'CJK' if ord(char) >= 0x2e80 else 'Latin'
        if font != last and current:
            runs.append('<font name="%s">%s</font>' % (last, escape(current)))
            current = ''
        current += char
        last = font
    if current:
        runs.append('<font name="%s">%s</font>' % (last, escape(current)))
    return ''.join(runs)


BODY = ParagraphStyle('Body', fontName='Latin', fontSize=10, leading=17, spaceAfter=9, wordWrap='CJK', textColor=colors.HexColor('#17222c'))
SUB = ParagraphStyle('Sub', parent=BODY, fontSize=11.5, leading=18, spaceBefore=10, spaceAfter=8)
TITLE = ParagraphStyle('Title', parent=BODY, fontSize=18, leading=27, spaceAfter=20)
SMALL = ParagraphStyle('Small', parent=BODY, fontSize=9, leading=14)


class Command(Flowable):
    def __init__(self, text):
        super().__init__()
        self.text = text
    def wrap(self, width, height):
        self.width = width
        self.fontsize = min(8.5, (width-20)/pdfmetrics.stringWidth(self.text, 'Mono', 1))
        self.lines = [self.text]
        if self.fontsize < 7.2:
            self.fontsize = 8.5
            columns = int((width-30)/pdfmetrics.stringWidth('M', 'Mono', self.fontsize))-4
            parts = textwrap.wrap(self.text, width=columns, break_long_words=False, break_on_hyphens=False)
            self.lines = [(line if index == 0 else '  '+line) + (' '+chr(92) if index < len(parts)-1 else '') for index,line in enumerate(parts)]
        self.height = 24+13*len(self.lines)
        return width, self.height
    def draw(self):
        self.canv.setFillColor(colors.HexColor('#f1f4f7'))
        self.canv.roundRect(0, 4, self.width, self.height-8, 3, stroke=0, fill=1)
        self.canv.setFillColor(colors.HexColor('#102a43'))
        self.canv.setFont('Mono', self.fontsize)
        for index,line in enumerate(self.lines):
            self.canv.drawString(10, self.height-19-13*index, line)


story = []
def text(value):
    story.append(Paragraph(rich(value), BODY))
def sub(value):
    story.append(Paragraph(rich(value), SUB))
def cmd(value):
    story.append(Command(value))
def page(number, title):
    if story:
        story.append(PageBreak())
    story.append(Paragraph(rich('%s  %s' % (number, title)), TITLE))
def table(rows, widths):
    rows = [[Paragraph(rich(v), SMALL) for v in row] for row in rows]
    item = Table(rows, colWidths=widths, hAlign='LEFT')
    item.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor('#e9eff5')),('VALIGN',(0,0),(-1,-1),'TOP'),('LINEBELOW',(0,0),(-1,0),.7,colors.HexColor('#a9b9c9')),('LINEBELOW',(0,1),(-1,-1),.3,colors.HexColor('#d6dfe7')),('LEFTPADDING',(0,0),(-1,-1),9),('RIGHTPADDING',(0,0),(-1,-1),9),('TOPPADDING',(0,0),(-1,-1),8),('BOTTOMPADDING',(0,0),(-1,-1),7)]))
    story.append(item)
    story.append(Spacer(1,12))

page('1', '解压、编译与环境准备')
text('在 Ubuntu 20.04 x86_64、ROS Noetic 和 Gazebo 11 环境中操作。把 robocup_soccer.zip 解压到主目录，得到 ~/robocup_soccer。以下命令在普通终端逐条执行。')
sub('1.1 安装 ROS 依赖')
cmd('source /opt/ros/noetic/setup.bash')
cmd('sudo apt update')
cmd('sudo apt install ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control ros-noetic-controller-manager ros-noetic-joint-state-controller ros-noetic-effort-controllers ros-noetic-robot-state-publisher ros-noetic-xacro ros-noetic-cv-bridge ros-noetic-image-view ros-noetic-message-filters python3-scipy python3-rospkg libeigen3-dev libyaml-cpp-dev libpcl-dev libprotobuf-dev protobuf-compiler ros-noetic-pcl-conversions ros-noetic-camera-info-manager ros-noetic-image-transport')
sub('1.2 编译并加载当前工程')
cmd('cd ~/robocup_soccer')
cmd('catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j4')
cmd('source devel/setup.bash')
cmd('rospack find soccer_robot')
text('输出应为 ~/robocup_soccer/src/soccer_robot。若找不到包，确认当前目录有 src，再重新完成本节的编译与 source。')
sub('1.3 每次新开终端')
text('下文各终端均先执行这三条命令。ROS 终端使用系统 Python；若已经激活 conda，先执行 conda deactivate。')
cmd('source /opt/ros/noetic/setup.bash')
cmd('cd ~/robocup_soccer')
cmd('source devel/setup.bash')

page('2','配置 YOLO11 与确认输入')
text('真值路线可以跳过本页的 YOLO 环境配置。视觉路线使用包内 reference_best.pt，也可以替换为自己训练的权重。')
sub('2.1 准备独立推理环境')
text('已经有 soccer_yolo11 环境时，直接执行配置命令。没有时，先创建：')
cmd('conda create -n soccer_yolo11 python=3.11 -y')
cmd('rosrun soccer_training setup_environment.py --conda-env soccer_yolo11')
text('配置会在本工程生成 .venv，并安装 PyTorch 和训练依赖。需要联网。CPU 环境使用以下命令替代上一条：')
cmd('rosrun soccer_training setup_environment.py --conda-env soccer_yolo11 --device cpu')
text('已有其他 Python 3.10/3.11 环境，也可使用 --python 后接该环境的实际解释器路径。不要填写其他电脑上的绝对路径。')
sub('2.2 检查文件')
cmd('rospack find soccer_training')
cmd('ls training/weights/reference_best.pt')
cmd('ls training/weights/yolo11n.pt')
text('reference_best.pt 用于直接运行；yolo11n.pt 用于重新训练。训练数据、标签、划分记录和训练入口均保留在工程中。完整采集与训练步骤见包内 YOLO11_操作步骤.pdf。')
sub('2.3 运行顺序')
text('启动暂停场景 → 启动导航并等待模型就绪 → 启动运动控制并按 2、4 → 播放仿真 → 调用开始服务。视觉路线应先加载模型，再播放仿真。')

page('3','第一次运行：真值导航')
sub('3.1 终端一：加载场景')
cmd('roslaunch soccer_robot simulation.launch')
text('保持该终端开启。场景默认暂停，机器人位于 (-2.5, 0)，足球位于 (-0.5, 0.2)，攻击方向为场地 +X 方向。')
sub('3.2 终端二：启动导航')
cmd('roslaunch soccer_robot navigation.launch mode:=truth')
text('导航尚未开始运动，等待后续调用 /soccer/start。')
sub('3.3 终端三：启动步态控制')
cmd('rosrun unitree_guide junior_ctrl')
text('点击终端三，按数字 2，等待约两秒，再按数字 4。此时 Gazebo 仍保持暂停。不要使用 w、a、s、d 等方向键。')
sub('3.4 终端四：播放并开始任务')
cmd('rosservice call /gazebo/unpause_physics "{}"')
text('等待约一秒，再执行：')
cmd('rosservice call /soccer/start "{}"')
text('返回 success: True 后，机器人开始接近足球。返回等待观测时，确认已播放、已经按 4，再次调用开始服务。')
cmd('rostopic echo /soccer/task/status')
text('正常过程为 APPROACH → ALIGN → KICK → VERIFY → GOAL。机器人利用前行步态使脚部碰撞足球，足球真实滚动并越过目标球门线。')

page('4','观察结果、录像与结束')
sub('4.1 查看俯视图')
cmd('rosrun image_view image_view __name:=soccer_overview image:=/soccer/overview/image_raw')
text('该窗口用于观察和录像，不参与机器人视觉导航。')
sub('4.2 录像')
text('在调用 /soccer/start 之前，新开终端并加载环境，然后运行：')
cmd('rosrun soccer_robot record_match.py --output media/match_truth_01.mp4 --seconds 180')
text('在另一个终端调用开始服务。进球后录像自动结束；也可在录像终端按 Ctrl+C。视频与同名 JSON 状态记录保存在 media。再次录像请使用新的文件名。')
sub('4.3 确认实际触球与进球')
cmd('rostopic echo /soccer/referee/events')
text('FOOT_CONTACT 表示脚部与足球发生实际碰撞；GOAL 包含足球越过球门线的位置和速度。/soccer/task/status 的最终状态应为 GOAL。')
sub('4.4 停止本轮')
cmd('rosservice call /soccer/cancel "{}"')
cmd('rosservice call /gazebo/pause_physics "{}"')
text('然后依次在录像、预览、导航、运动控制和场景终端按 Ctrl+C。重新设置初始位置时，完整关闭这一轮后再启动新场景。不要同时运行两份运动控制或两份导航。')

page('5','更换机器人和足球起点')
text('每次完整关闭上一轮，重新执行第 3 页的启动过程，只替换场景命令。建议先使用真值路线检查位置，再使用视觉路线。')
sub('5.1 左侧起点')
cmd('roslaunch soccer_robot simulation.launch scenario:=left')
text('机器人 (-2.8, -0.6)，朝向 0.5 rad；足球 (-0.6, 0.4)。')
sub('5.2 右侧起点')
cmd('roslaunch soccer_robot simulation.launch scenario:=right')
text('机器人 (-2.2, 0.9)，朝向 -0.4 rad；足球 (-0.2, -0.3)。')
sub('5.3 自定义位置')
cmd('roslaunch soccer_robot simulation.launch robot_x:=-2.6 robot_y:=-0.3 robot_yaw:=0.2 ball_x:=-0.7 ball_y:=0.15')
text('位置单位为米，朝向单位为弧度。球场边线为 x=±4.5、y=±3。初始足球应在场内并与机器人保持距离；视觉路线从能够看见足球和 +X 球门的位置开始。')
sub('5.4 视觉定位初始值')
text('启动参数 robot_x、robot_y、robot_yaw 同时作为视觉匹配的初始位姿。后续采用足端里程计预测和视觉/EKF 定位结果继续匹配。更换起点使用上述参数，不要在启动后直接拖动模型。')
text('无纹理的对称球场存在 180° 歧义，初始朝向用于确定攻击哪一侧球门。纯相对视觉路线则朝当前前方观测到的球门踢球，起步时应面向 +X 球门。')

page('6','视觉定位与 EKF 导航')
text('完整关闭上一轮后操作。首次先使用默认起点。第 2 页的环境配置只需成功执行一次。')
sub('6.1 终端一：场景保持暂停')
cmd('roslaunch soccer_robot simulation.launch')
sub('6.2 终端二：加载视觉导航')
cmd('roslaunch soccer_robot navigation.launch mode:=vision use_ekf:=true')
text('本命令同时启动双相机检测、RGB-D 地标匹配、足端里程计、EKF 和踢球控制。两个检测窗口在播放仿真后显示。')
sub('6.3 终端三：确认模型已加载')
cmd('rostopic echo /soccer_vision/status')
text('等待 READY，然后按 Ctrl+C 结束这条查看命令。再运行：')
cmd('rosrun unitree_guide junior_ctrl')
text('在终端三按 2，等待约两秒，再按 4。')
sub('6.4 终端四：播放并开始')
cmd('rosservice call /gazebo/unpause_physics "{}"')
text('等待约一秒，随后调用：')
cmd('rosservice call /soccer/start "{}"')
text('返回 success: True 后查看任务状态。导航使用相机检测和深度估计足球位置，场地线/球门柱匹配确定机器人位姿，EKF 融合视觉与足端里程计。')
cmd('rostopic echo /soccer/task/status')

page('7','切换视觉方案与检查观测')
sub('7.1 使用纯视觉定位输出')
text('关闭本轮，重新启动暂停场景，再将第 6.2 节的命令替换为：')
cmd('roslaunch soccer_robot navigation.launch mode:=vision use_ekf:=false')
text('此时控制直接使用 /soccer/vision/odom，定位仍以足端里程计增量作匹配预测，不执行 EKF 融合。后续按第 6 页启动控制、播放和开始。')
sub('7.2 使用相对视觉踢球')
text('关闭本轮并重新启动暂停场景。导航命令改为：')
cmd('roslaunch soccer_robot navigation.launch mode:=relative use_ekf:=false')
text('该方案直接在机器人自身坐标中计算足球到球门的方向和球后站位，不依赖全局定位结果做导航。足端里程计用于运动反馈存活检查。后续启动过程与第 6 页相同。')
sub('7.3 查看观测与匹配结果')
cmd('rostopic echo /soccer/vision/observations')
text('ball 为相机估计的足球相对坐标；goal 为相对球门中心；matching 为本次地标匹配是否通过。normal 为向下倾斜相机，horizontal 为水平相机，两者共同提供足球和场地观测。')
cmd('rostopic echo /soccer/vision/status')
cmd('rostopic echo /soccer/ekf/ready')
text('MATCHED 表示匹配成功；EKF 路线应收到 data: True。等待观测时先检查画面是否包含球和完整球门、模型是否 READY、Gazebo 是否在播放。')

page('8','替换权重与保留训练流程')
sub('8.1 重新训练')
text('按第 1.3 节加载环境。使用保留的数据集执行：')
cmd('rosrun soccer_training train.py --data datasets/reference_refined/data.yaml --epochs 80 --batch 16 --device auto --name soccer_run01')
text('训练完成后，权重位于 training/runs/soccer_run01/weights/best.pt。每次训练使用新的 --name。完整的数据采集、标注与检查流程见 YOLO11_操作步骤.pdf。')
sub('8.2 验证新权重')
cmd('rosrun soccer_training validate.py --data datasets/reference_refined/data.yaml --weights training/runs/soccer_run01/weights/best.pt --split test --name soccer_test01')
text('结果保存在 training/evaluation/soccer_test01。模型类别顺序应为 ball、goal、field_marking。')
sub('8.3 在导航中使用新权重')
text('完整关闭上一轮，重新启动暂停场景。使用：')
cmd('roslaunch soccer_robot navigation.launch mode:=vision use_ekf:=true weights:=training/runs/soccer_run01/weights/best.pt')
text('按第 6 页等待 READY，启动运动控制，播放仿真并开始。reference_best.pt 始终保留，可通过不传 weights 参数恢复默认模型。')
sub('8.4 双相机单独预览')
cmd('rosrun image_view image_view __name:=soccer_horizontal image:=/d435_horizontal/color/image_raw')
text('另开终端执行：')
cmd('rosrun image_view image_view __name:=soccer_normal image:=/d435_normal/color/image_raw')
text('两个窗口使用不同节点名，可同时显示。')

page('9','状态处理与参数调整')
table([['状态','处理步骤'],['DATA_LOST','检查仿真是否暂停、相机/IMU/定位是否中断。恢复数据后重新调用开始服务；球已经滚出视野则重启本轮。'],['BALL_OUT_OF_VIEW','结束本轮，调整初始位置使足球与攻击球门在前方可见。'],['NO_GOAL / TIMEOUT','查看录像与触球记录。结束本轮，缩小横向偏差或调整球后站位，再重启。'],['OUT_OF_FIELD','重新启动场景，将足球和机器人放回场内。'],['GOAL','本轮完成。结束或重新启动场景更换起点。']], [138,385])
sub('9.1 调整控制参数')
text('停止导航，打开 src/soccer_robot/config/control.yaml。stand_off 为球后站位距离，foot_offset 为对准右脚的横向站位偏移；approach_speed 为接近速度；kick_speed 和 kick_duration 为前行触球速度与持续时间。修改后重新启动导航，无需重新编译 Python。')
text('建议先保留默认参数，分别对默认、left、right 起点录像。若一直停在球侧，先检查画面和 position_error、heading_error，再小幅调整参数。')
sub('9.2 再次运行')
text('足球不会在任务过程中自动回到初始位置。完成或中断一轮后，按第 4.4 节关闭，再按第 3 页或第 6 页重启。只调用 /soccer/start 不会重置机器人和足球。')


def decorate(canvas, doc):
    canvas.saveState()
    canvas.setStrokeColor(colors.HexColor('#b8c6d2'))
    canvas.line(36,810,559,810)
    canvas.setFont('Latin',8)
    canvas.setFillColor(colors.HexColor('#526779'))
    canvas.drawString(36,820,'RoboCup G1 | Soccer')
    canvas.drawRightString(559,27,str(doc.page))
    canvas.restoreState()


def build():
    target=ROOT/'操作步骤.pdf'
    doc=SimpleDocTemplate(str(target),pagesize=A4,rightMargin=36,leftMargin=36,topMargin=57,bottomMargin=46,title='RoboCup G1 仿真足球赛操作步骤',author='RoboCup')
    doc.build(story,onFirstPage=decorate,onLaterPages=decorate)
    print(target)

if __name__=='__main__':build()
