from docx import Document
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

OUT = r"C:\Users\11832\Desktop\Shaobing-20261213\雷达安装外参测量问题与测法-20261220.docx"

ITEMS = [
    (
        "雷达是只随云台 yaw 轴转动、pitch 转动时不动吗？",
        "把 yaw 置零，低速向左右各转约 30°，看雷达是否随 yaw 同步转动；再固定 yaw，把 pitch 从 0° 缓慢转到上下极限，观察并触摸雷达是否产生位移或转动。重复 3 次并拍照记录；可用百分表顶住雷达侧面，复核 pitch 过程中是否有位移。",
    ),
    (
        "车体坐标系的原点、+X 和 +Y 方向在哪里？",
        "按底盘图纸或车体已有基准标记确定车头方向为 +X、左侧为 +Y，选定原点并贴标记。用拉线或激光水平仪把 X、Y 轴延长到测量区域，沿轴线贴胶带作为基准线，后续尺寸都从基准线量起。",
    ),
    (
        "yaw 轴的中心线在哪里？",
        "在云台 yaw 活动件或轴套上、上下两个高度各画一个圆或取中心标记；用卡尺或卷尺测圆心，也可以直接找轴套中心；用铅垂线或激光垂准仪检查两点连线是否竖直，并把这条线向下投到地面。",
    ),
    (
        "yaw 轴与地面的交点 A 在哪里？",
        "把上一步得到的中心线用铅垂线或激光垂准仪投影到 z=0 地面，投影点即为 A，贴标记。再换一个高度重复投影一次，两次投影重合才确认 A；记录铅垂线或激光是否保持铅直。",
    ),
    (
        "A 点相对车体原点的 x_A、y_A 是多少？",
        "在 yaw=0 时，从车体原点和 X/Y 基准线拉钢卷尺到 A 点，分别量 A 到 Y 轴的距离（x_A）和 A 到 X 轴的距离（y_A）；每次重新贴点独立测 3 次，取中位数，单位 mm，并记录所用基准和量具。",
    ),
    (
        "雷达外参参考点 O 具体指雷达上的哪一点？",
        "按所用雷达模型确定 O（底座中心、激光中心或外壳固定标记点），在实物上贴醒目标记，并从正面、侧面、俯视各拍一张照片；记录该点相对雷达外壳的位置，之后所有 O 的测量都用同一点。",
    ),
    (
        "yaw=0 时 O 的 x_O、y_O 是多少？",
        "把 yaw 转到零位反馈并保持不动；用铅垂线从 O 点向下投影到地面（或用直角尺把 O 投到地面），按车体 X/Y 基准线拉尺量出 x_O、y_O；独立测 3 次取中位数，每次记录当时的 yaw 反馈值。",
    ),
    (
        "O 的高度 z_O 是多少？",
        "用钢卷尺或高度尺从 z=0 地面垂直量到 O 点；在 O 点与地面之间拉直尺或线检查是否垂直；独立测 3 次取中位数，单位 mm。",
    ),
    (
        "yaw=0 时雷达的朝向角 roll、pitch、yaw 是多少？",
        "在雷达本体上标出 O、PX（+X 方向约 100 mm）、PZ（+Z 方向约 100 mm）三个点；在 yaw=0 时用卷尺和高度尺分别测量 PX、PZ 在车体坐标系下的 x/y/z；用 O、PX、PZ 三点向量按 R=Rz(yaw)·Ry(pitch)·Rx(roll) 反解 roll/pitch/yaw，或从 CAD 模型读取安装姿态后用三点实测复核。三点坐标各测 3 次取中位数。",
    ),
    (
        "yaw 轴的竖直偏差是多少？",
        "竖直偏差是指 yaw 轴线与铅垂线的夹角。把数字倾角仪贴在垂直于 yaw 轴的端面、轴承座或旋转平台上，沿车体 X、Y 两个方向读倾角 α、β，竖直偏差 θ=arccos(cos α·cos β)（小角度时约为 √(α²+β²)）；也可在 yaw 轴上下相距 H 的两点测水平偏移量 d，按 θ=atan(d/H) 计算。在安全范围内低速转 yaw，观察读数是否明显变化并记录最大值。",
    ),
    (
        "摄像头/雷达回正时编码器反馈是否为 0？yaw 正方向是否为俯视逆时针？",
        "把摄像头/雷达转到车体正前方做机械标记并固定，读取此时 yaw 关节反馈值并记录；回正时反馈不一定是 0，若不为 0 记下数值作为零位偏差，标定时要减去它。再向车体左侧（俯视逆时针）转约 30°，读取反馈并记录增减方向；反馈增大方向必须对应俯视逆时针。每次转回正前方时核对反馈回到原读数；若方向相反，记录后改标定符号。",
    ),
    (
        "雷达在 yaw 活动件上是否刚性固定，有无松动或间隙？",
        "关闭云台动力或使能后，用手轻推、轻拉雷达外壳和支架，检查螺钉、支架、连接件是否松动；在 yaw 缓慢转动过程中观察有无卡滞、异响、晃动；记录检查结果并拍照。",
    ),
    (
        "不同 yaw 姿态下，O 点的实际位置是否与计算位置一致？",
        "分别把 yaw 转到 0°、+30°、-30°（安全限位内），每个姿态保持不动，按第 7 条方法测 O 的地面投影 x_O、y_O，并记录当时的 yaw 反馈；用 A 点和 yaw=0 的 O 计算预测位置 t(yaw)=A+Rz(yaw)·(O0−A)，与各姿态实测比较，记录 X/Y 方向差值及最大值（mm）。每个角度重复 2 次。",
    ),
    (
        "pitch 转动时雷达在 X/Y/Z 方向的最大位移和转角是多少？",
        "yaw 固定后，把百分表分别顶在雷达外壳的正面、侧面、顶面（或贴参考标记用高度尺粗测）；慢速将 pitch 从一端转到另一端，记录各方向表针读数的最大变化（mm）及是否发生转动；重复 3 次并拍照。",
    ),
    (
        "yaw 关节反馈是否与雷达实际转角一致，有无跳变或延迟？",
        "在雷达上贴一条与车体前向对齐的标记；将 yaw 缓慢转到约 ±30° 再回零，分别记录机械角度（量角器或手机水平仪）和关节反馈角度；再快速转一次后停稳，核对最终反馈与机械角度；记录差值、跳变和明显滞后。",
    ),
    (
        "写入外参后，TF 中的雷达位置和姿态与实际测量是否一致？",
        "在 yaw=0、+30°、-30° 时用 TF 查看 base_footprint→front_mid360 的平移和旋转，同时按第 7、9 条实测 O 和姿态；把 TF 数值换算到同一坐标系后与实测比较，记录各方向差值；并确认 TF 链为 base_footprint→gimbal_yaw→front_mid360，中间没有 gimbal_pitch。",
    ),
    (
        "同一批测量数据的重复性如何，最终采用哪个值？",
        "对第 5、7、8、9、13 条中涉及的尺寸，每次重新贴点或重新拉尺，独立测量 3 次，记录每次读数、中位数以及最大值与最小值之差；把 yaw 转一圈回到零位后再测一次 O 的 x/y/z，确认与初始值一致；最终值取中位数，注明单位和测量人。",
    ),
]


def set_run_font(run, name="微软雅黑", size=10.5, bold=False, color=None):
    run.font.name = name
    run._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), name)
    run.font.size = Pt(size)
    run.font.bold = bold
    if color is not None:
        run.font.color.rgb = RGBColor(*color)


def shade_cell(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    tc_pr.append(shd)


def repeat_header(row):
    tr_pr = row._tr.get_or_add_trPr()
    tbl_header = OxmlElement("w:tblHeader")
    tbl_header.set(qn("w:val"), "true")
    tr_pr.append(tbl_header)


def no_split(row):
    tr_pr = row._tr.get_or_add_trPr()
    cant_split = OxmlElement("w:cantSplit")
    cant_split.set(qn("w:val"), "true")
    tr_pr.append(cant_split)


def write_cell(cell, text, bold=False, size=10.5, color=None, align=WD_ALIGN_PARAGRAPH.LEFT):
    cell.text = ""
    p = cell.paragraphs[0]
    p.alignment = align
    p.paragraph_format.space_before = Pt(2)
    p.paragraph_format.space_after = Pt(2)
    p.paragraph_format.line_spacing = 1.25
    run = p.add_run(text)
    set_run_font(run, size=size, bold=bold, color=color)


doc = Document()
section = doc.sections[0]
section.page_width = Cm(21.0)
section.page_height = Cm(29.7)
section.left_margin = Cm(1.8)
section.right_margin = Cm(1.8)
section.top_margin = Cm(1.6)
section.bottom_margin = Cm(1.6)

title = doc.add_paragraph()
title.alignment = WD_ALIGN_PARAGRAPH.CENTER
title.paragraph_format.space_before = Pt(0)
title.paragraph_format.space_after = Pt(10)
tr = title.add_run("雷达安装外参测量：问题与测法")
set_run_font(tr, name="微软雅黑", size=18, bold=True, color=(0x1F, 0x3A, 0x5F))

table = doc.add_table(rows=1, cols=2)
table.style = "Table Grid"
table.alignment = WD_TABLE_ALIGNMENT.CENTER
table.autofit = False
widths = (Cm(6.6), Cm(10.8))

hdr = table.rows[0]
repeat_header(hdr)
no_split(hdr)
for cell, text, width in zip(hdr.cells, ("问题", "怎么测"), widths):
    cell.width = width
    cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
    shade_cell(cell, "1F3A5F")
    write_cell(cell, text, bold=True, size=11, color=(0xFF, 0xFF, 0xFF), align=WD_ALIGN_PARAGRAPH.CENTER)

for idx, (question, method) in enumerate(ITEMS, start=1):
    row = table.add_row()
    no_split(row)
    cells = row.cells
    for cell, width in zip(cells, widths):
        cell.width = width
        cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
    write_cell(cells[0], f"{idx}. {question}", bold=True, size=10.5)
    write_cell(cells[1], method, size=10.5)

for col, width in zip(table.columns, widths):
    col.width = width

doc.save(OUT)
print(OUT)
