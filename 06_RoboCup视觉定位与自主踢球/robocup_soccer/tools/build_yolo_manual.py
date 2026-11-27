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

page('1', '解压与环境准备')
text('以下以解压到 ~/robocup_soccer 为例。解压到其他目录时，将命令中的目录替换为实际路径。')
sub('1.1 加载 ROS 并进入工程')
cmd('source /opt/ros/noetic/setup.bash')
cmd('cd ~/robocup_soccer')
sub('1.2 编译并加载工作空间')
cmd('catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j4')
cmd('source devel/setup.bash')
cmd('rospack find soccer_training')
text('确认输出为当前解压目录下的 src/soccer_training，再执行环境配置。')
sub('1.3 创建训练环境')
text('首次使用时，通过 Miniconda 或 Anaconda 创建 Python 3.11 环境。已有 soccer_yolo11 环境时，跳过创建命令：')
cmd('conda create -n soccer_yolo11 python=3.11 -y')
cmd('rosrun soccer_training setup_environment.py --conda-env soccer_yolo11')
text('已有 Python 3.10/3.11 解释器时，也可使用 --python 指定此电脑上的解释器路径。使用 CPU 时，在配置命令末尾添加 --device cpu。')
sub('1.4 每次新开终端')
text('每个新终端先执行以下命令。ROS 终端保持系统 Python 环境，不需要 conda activate：')
cmd('source /opt/ros/noetic/setup.bash')
cmd('cd ~/robocup_soccer')
cmd('source devel/setup.bash')

page('2', '仿真启动与图像预览')
sub('2.1 启动球场')
text('按第 1.4 节加载当前终端环境。终端一运行并保持开启：')
cmd('roslaunch soccer_vision simulation.launch')
sub('2.2 启动运动控制')
text('终端二运行并保持开启：')
cmd('rosrun unitree_guide junior_ctrl')
text('保持 Gazebo 暂停。在终端二按 2，等待约两秒，再按 4。')
sub('2.3 取消暂停')
text('终端三执行：')
cmd('rosservice call /gazebo/unpause_physics "{}"')
text('在终端二使用 W/S 前后移动、A/D 横移、J/L 转向；按空格将运动指令归零。')
sub('2.4 查看两路图像')
text('分别在两个空闲终端运行：')
cmd('rosrun image_view image_view __name:=view_horizontal image:=/d435_horizontal/color/image_raw')
cmd('rosrun image_view image_view __name:=view_normal image:=/d435_normal/color/image_raw')
text('水平相机查看远处足球、球门和标线；倾斜相机查看近处足球和标线。')

page('3', '图像采集')
sub('3.1 按移动距离或角度采样')
text('在空闲终端启动采集，再回运动控制终端移动机器人：')
cmd('rosrun soccer_vision collect_images.py --session capture_a --mode motion --distance 0.3 --angle 15 --limit 30')
text('累计移动 0.3 米或转向 15 度时保存一组图像，最短间隔一秒。每组包含两路相机，共保存 60 张图像。')
sub('3.2 更换位置继续采集')
text('分别沿球门正面、球场中部和球门侧面采集。各组都应包含足球、球门和标线。')
cmd('rosrun soccer_vision collect_images.py --session capture_b --mode motion --distance 0.3 --angle 15 --limit 30')
cmd('rosrun soccer_vision collect_images.py --session capture_c --mode motion --distance 0.3 --angle 15 --limit 30')
text('采集完成或按 Ctrl+C 结束后，回运动控制终端按空格停止移动。新增采集使用新的 session 名称。')
sub('3.3 整理图像')
text('图像保存在 datasets/raw/capture_a/images、capture_b/images 和 capture_c/images。文件名中的 horizontal 与 normal 区分两路相机。')
text('浏览并删除严重模糊或重复的图像。保留不同距离、角度、遮挡情况，以及少量没有目标的背景图。')
sub('3.4 按时间采样')
cmd('rosrun soccer_vision collect_images.py --session capture_time --mode time --interval 1 --limit 30')
text('按时间采样时，每秒保存一组。按距离或角度采样时，机器人停住后程序会等待移动。采集目录已存在时，使用新的 session 名称。')

page('4', '图像标注')
sub('4.1 打开标注工具')
cmd('rosrun soccer_vision annotate.py --session capture_a')
text('先按类别数字，再按住鼠标左键拖出矩形框。')
table([['数字','类别','框选范围'],['0','ball','足球外轮廓。'],['1','goal','左右门柱和横梁组成的整座门框。'],['2','field_marking','每段独立直线分别框选；中圈整体框选。']], [48,118,357])
text('物体部分出画时框选图像内部分。标线框可以交叠，球门不重复标为标线。')
sub('4.2 保存与切换')
table([['按键','操作'],['S','保存并下一张。背景图也按 S，保存空标签。'],['U','撤销最后一个框。'],['A / D','上一张 / 下一张；不自动保存当前修改。'],['Q','退出；退出前先保存当前修改。']], [85,438])
sub('4.3 完成其余采集组')
cmd('rosrun soccer_vision annotate.py --session capture_b')
cmd('rosrun soccer_vision annotate.py --session capture_c')
text('标签保存在各组的 labels 目录中。每张图片对应同名 txt，每行格式为：类别 中心x 中心y 宽 高，坐标范围为 0～1。')

page('5', '数据集划分与模型训练')
sub('5.1 划分数据集')
cmd('rosrun soccer_vision prepare_dataset.py --sessions capture_a capture_b capture_c --name soccer')
text('输出配置文件 datasets/soccer/data.yaml。至少使用三个不同区域的采集组；同组图片进入同一集合。仅有三个组时，训练、验证和测试集合各分一组。')
sub('5.2 检查数据集')
cmd('rosrun soccer_vision check_dataset.py --name soccer')
text('检查通过后开始训练。缺标签时补齐标签；缺类别时补充数据和标注。数据集目录已存在时，更换 --name，并将后续 --data 路径改为对应名称。')
sub('5.3 训练模型')
text('采集结束后可以关闭仿真和运动控制终端。训练不需要 Gazebo 运行。')
cmd('rosrun soccer_training train.py --data datasets/soccer/data.yaml --epochs 80 --name run1')
text('默认图像尺寸 640、batch 16，自动选择 GPU。显存不足时添加 --batch 8 或 --batch 4；使用 CPU 时添加 --device cpu。')
sub('5.4 查看训练结果')
text('打开 training/runs/run1：weights/best.pt 为最佳模型，args.yaml 为训练参数，results.csv 和 results.png 为各轮指标与损失曲线，BoxPR_curve.png 为 PR 曲线。')
sub('5.5 调整参数重新训练')
cmd('rosrun soccer_training train.py --data datasets/soccer/data.yaml --epochs 120 --name run2')
text('每次训练使用新的实验名称。修改 --name 后，后续评估、视频预测和实时检测也要使用对应目录中的权重。')

page('6', '模型评估与视频预测')
sub('6.1 评估测试集')
cmd('rosrun soccer_training validate.py --data datasets/soccer/data.yaml --weights training/runs/run1/weights/best.pt --name run1_test')
text('默认评估 test 集。结果位于 training/evaluation/run1_test，查看 metrics.json、混淆矩阵和预测图片。')
sub('6.2 录制视频')
text('按第 2 步重新启动仿真与运动控制。启动录像后移动机器人：')
cmd('rosrun soccer_vision record_video.py --camera horizontal --seconds 20 --output media/capture.mp4')
text('录完回控制终端按空格停止移动。使用倾斜相机时，将 horizontal 改为 normal，并更换输出文件名。')
sub('6.3 预测视频')
cmd('rosrun soccer_training predict.py --weights training/runs/run1/weights/best.pt --source media/capture.mp4 --name run1_video')
text('输出位于 training/predictions/run1_video，包含带框视频和逐帧标签。视频文件通常为 capture.avi。重复评估或预测时，更换 --name；重复录像时，更换 --output。')
sub('6.4 使用已有视频')
cmd('rosrun soccer_training predict.py --weights training/weights/reference_best.pt --source media/predict.mp4 --name reference_video_new')
text('打开对应输出目录中的视频，查看足球、球门和标线的检测结果。')

page('7', '实时检测、导出与停止')
sub('7.1 加载检测模型')
text('使用压缩包中的已有模型：')
cmd('roslaunch soccer_vision detect.launch')
text('保持仿真和运动控制运行。若已有检测程序，先在其终端按 Ctrl+C 关闭，再启动：')
cmd('roslaunch soccer_vision detect.launch weights:=training/runs/run1/weights/best.pt')
text('自动打开水平、倾斜两路检测画面。移动或转向，查看不同视角的检测结果。')
sub('7.2 查看检测数据')
cmd('rostopic echo /soccer_vision/detections')
text('输出包含相机名称、时间戳、类别、置信度和像素框。按 Ctrl+C 结束查看。')
sub('7.3 导出 ONNX')
cmd('rosrun soccer_training export.py --weights training/runs/run1/weights/best.pt')
text('导出文件保存在原权重旁，文件名为 best.onnx。')
sub('7.4 停止运行')
text('先在运动控制终端按空格停止移动，再在检测、采集或录像终端按 Ctrl+C。')
cmd('rosservice call /gazebo/pause_physics "{}"')
text('最后在运动控制终端、仿真终端分别按 Ctrl+C，等待退出后再启动新场景。')

page('8', '自动采集与训练')
sub('8.1 启动固定机体采集模式')
text('本节为可选流程。第 3～7 节已经构成完整的人工采集、训练和检测流程。需要自动生成标签时，关闭现有仿真与运动控制后执行本节。')
cmd('roslaunch soccer_vision simulation.launch dataset_mode:=true')
text('在另一终端取消暂停；此模式不启动运动控制器。')
cmd('rosservice call /gazebo/unpause_physics "{}"')
sub('8.2 自动采集')
cmd('rosrun soccer_vision collect_reference.py --session capture_auto --poses 240')
text('输出位于 datasets/raw/capture_auto，包含两路相机图像和投影生成的标签。')
sub('8.3 复核标签')
cmd('rosrun soccer_vision annotate.py --session capture_auto')
text('查看并修正标注，按 S 保存。')
sub('8.4 划分、检查与训练')
cmd('rosrun soccer_vision prepare_dataset.py --sessions capture_auto --name soccer_auto')
cmd('rosrun soccer_vision check_dataset.py --name soccer_auto')
cmd('rosrun soccer_training train.py --data datasets/soccer_auto/data.yaml --epochs 60 --name auto1')
text('训练结果位于 training/runs/auto1，后续评估与检测按第 6～7 步替换对应路径执行。')

page('9', '追加数据与继续训练')
sub('9.1 采集步态图像')
text('本节为可选追加训练流程，接第 8 节执行。关闭固定机体模式，按第 2 步启动正常仿真和运动控制，再采集：')
cmd('rosrun soccer_vision collect_live_reference.py --session capture_gait --limit 60')
text('输出位于 datasets/raw/capture_gait，共 120 张双相机图像及投影标签。')
sub('9.2 复核新增标签')
cmd('rosrun soccer_vision annotate.py --session capture_gait')
sub('9.3 追加到训练集')
cmd('rosrun soccer_vision prepare_dataset.py --sessions capture_auto --train-only-sessions capture_gait --name soccer_refined')
text('新增图像只加入训练集，原采集组的验证和测试划分保持一致。')
cmd('rosrun soccer_vision check_dataset.py --name soccer_refined')
sub('9.4 从已有权重继续训练')
cmd('rosrun soccer_training train.py --data datasets/soccer_refined/data.yaml --weights training/runs/auto1/weights/best.pt --epochs 30 --name refine1')
text('结果位于 training/runs/refine1。按第 6 步评估新权重，按第 7 步加载新权重进行实时检测。')


def decorate(canvas, doc):
    canvas.saveState()
    canvas.setStrokeColor(colors.HexColor('#d6dfe7'))
    canvas.line(36, A4[1]-37, A4[0]-36, A4[1]-37)
    canvas.setFont('Latin',8)
    canvas.setFillColor(colors.HexColor('#526778'))
    canvas.drawString(36,A4[1]-27,'RoboCup G1 | YOLO11')
    canvas.drawRightString(A4[0]-36,25,str(doc.page))
    canvas.restoreState()


def build():
    target = ROOT/'YOLO11_操作步骤.pdf'
    doc = SimpleDocTemplate(str(target),pagesize=A4,rightMargin=36,leftMargin=36,topMargin=57,bottomMargin=46,
                            title='RoboCup G1 YOLO11 操作步骤',author='RoboCup vision')
    doc.build(story,onFirstPage=decorate,onLaterPages=decorate)
    print(target)


if __name__ == '__main__':
    build()
