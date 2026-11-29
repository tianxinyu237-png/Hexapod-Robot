# -*- coding: utf-8 -*-
"""六足机器人 软件架构 PPT 生成器 —— 所有数字均取自真实代码与编译产物"""
import os
from pptx import Presentation
from pptx.util import Inches as In, Pt, Emu
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.enum.shapes import MSO_SHAPE
from pptx.oxml.ns import qn
from lxml import etree

# ---------------- 调色板 ----------------
NAVY   = RGBColor(0x0F, 0x17, 0x2A)
BLUE   = RGBColor(0x0E, 0xA5, 0xE9)   # 天蓝
PURPLE = RGBColor(0xC0, 0x84, 0xFC)   # 暗紫
SLATE  = RGBColor(0x64, 0x74, 0x8B)
INK    = RGBColor(0x1E, 0x29, 0x3B)
CARD   = RGBColor(0xF8, 0xFA, 0xFC)
BORDER = RGBColor(0xE2, 0xE8, 0xF0)
WHITE  = RGBColor(0xFF, 0xFF, 0xFF)
CODEBG = RGBColor(0x0F, 0x17, 0x2A)
CODEIN = RGBColor(0xE2, 0xE8, 0xF0)
AMBER  = RGBColor(0xF5, 0x9E, 0x0B)

CN, MONO = "微软雅黑", "Consolas"
W, H = 10.0, 5.625


def set_cn(run, font=CN, size=None, bold=None, color=None, italic=None):
    run.font.name = font
    rPr = run._r.get_or_add_rPr()
    latin = rPr.find(qn("a:latin"))
    ea = rPr.find(qn("a:ea"))
    if ea is None:
        ea = etree.SubElement(rPr, qn("a:ea"))
        if latin is not None:
            latin.addnext(ea)
    ea.set("typeface", font)
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.font.bold = bold
    if italic is not None:
        run.font.italic = italic
    if color is not None:
        run.font.color.rgb = color


def tbox(s, x, y, w, h, anchor=MSO_ANCHOR.TOP, wrap=True):
    tb = s.shapes.add_textbox(In(x), In(y), In(w), In(h))
    tf = tb.text_frame
    tf.word_wrap = wrap
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = anchor
    return tb


def para(tf, first=False, space_before=0, space_after=0, line=None, align=None):
    p = tf.paragraphs[0] if first else tf.add_paragraph()
    p.space_before = Pt(space_before)
    p.space_after = Pt(space_after)
    if line:
        p.line_spacing = line
    if align is not None:
        p.alignment = align
    return p


def run(p, text, **kw):
    r = p.add_run()
    r.text = text
    set_cn(r, **kw)
    return r


def rect(s, x, y, w, h, fill=None, line=None, lw=0.75, shape=MSO_SHAPE.ROUNDED_RECTANGLE, adj=0.08):
    sp = s.shapes.add_shape(shape, In(x), In(y), In(w), In(h))
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        try:
            sp.adjustments[0] = adj
        except Exception:
            pass
    if fill is None:
        sp.fill.background()
    else:
        sp.fill.solid()
        sp.fill.fore_color.rgb = fill
    if line is None:
        sp.line.fill.background()
    else:
        sp.line.color.rgb = line
        sp.line.width = Pt(lw)
    sp.shadow.inherit = False
    tf = sp.text_frame
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = In(0.08)
    tf.margin_top = tf.margin_bottom = In(0.03)
    return sp


def arrow(s, x, y, w=0.26, h=0.16, color=None):
    sp = s.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW, In(x), In(y), In(w), In(h))
    sp.fill.solid()
    sp.fill.fore_color.rgb = color or RGBColor(0xCB, 0xD5, 0xE1)
    sp.line.fill.background()
    sp.shadow.inherit = False
    return sp


PAGE = [0]


def new_slide(prs, title, kicker=None, dark=False):
    s = prs.slides.add_slide(prs.slide_layouts[6])
    bg = s.background.fill
    bg.solid()
    bg.fore_color.rgb = NAVY if dark else WHITE
    # 顶部色条
    b1 = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(0), In(0), In(3.2), In(0.055))
    b1.fill.solid(); b1.fill.fore_color.rgb = BLUE; b1.line.fill.background(); b1.shadow.inherit = False
    b2 = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(3.2), In(0), In(W - 3.2), In(0.055))
    b2.fill.solid(); b2.fill.fore_color.rgb = PURPLE; b2.line.fill.background(); b2.shadow.inherit = False

    if title:
        tb = tbox(s, 0.62, 0.20, 8.9, 0.48)
        p = para(tb.text_frame, first=True)
        run(p, title, size=25, bold=True, color=WHITE if dark else NAVY)
    if kicker:
        tb = tbox(s, 0.62, 0.72, 8.9, 0.26)
        p = para(tb.text_frame, first=True)
        run(p, kicker, size=11.5, color=RGBColor(0x94, 0xA3, 0xB8) if dark else SLATE)

    if title:
        hr = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(0.62), In(1.05), In(8.76), In(0.012))
        hr.fill.solid(); hr.fill.fore_color.rgb = RGBColor(0x1E, 0x29, 0x3B) if dark else BORDER
        hr.line.fill.background(); hr.shadow.inherit = False

    PAGE[0] += 1
    ft = tbox(s, 0.62, 5.30, 6.0, 0.22)
    p = para(ft.text_frame, first=True)
    run(p, "六足机器人 · 软件架构 · 田博元", size=8.5, color=RGBColor(0x47, 0x55, 0x69) if dark else RGBColor(0x94, 0xA3, 0xB8))
    pn = tbox(s, 8.6, 5.30, 0.78, 0.22)
    p = para(pn.text_frame, first=True, align=PP_ALIGN.RIGHT)
    run(p, f"{PAGE[0]:02d}", size=8.5, color=RGBColor(0x47, 0x55, 0x69) if dark else RGBColor(0x94, 0xA3, 0xB8))
    return s


def notes(s, text):
    s.notes_slide.notes_text_frame.text = text
    for p in s.notes_slide.notes_text_frame.paragraphs:
        for r in p.runs:
            set_cn(r, size=11)


def card(s, x, y, w, h, heading, body, accent=BLUE, hsize=11.5, bsize=9.5):
    sp = rect(s, x, y, w, h, fill=CARD, line=BORDER, adj=0.06)
    bar = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(x), In(y + 0.10), In(0.035), In(h - 0.20))
    bar.fill.solid(); bar.fill.fore_color.rgb = accent; bar.line.fill.background(); bar.shadow.inherit = False
    tb = tbox(s, x + 0.16, y + 0.10, w - 0.30, h - 0.18)
    tf = tb.text_frame
    p = para(tf, first=True, space_after=3)
    run(p, heading, size=hsize, bold=True, color=NAVY)
    for ln in body:
        p = para(tf, space_after=1.5, line=1.18)
        if ln.startswith("`") and ln.endswith("`"):
            run(p, ln[1:-1], font=MONO, size=bsize - 0.5, color=BLUE)
        else:
            run(p, ln, size=bsize, color=INK)
    return sp


def style_cell(cell, text, size=9, bold=False, color=INK, font=CN, fill=None, align=PP_ALIGN.LEFT):
    if fill is not None:
        cell.fill.solid(); cell.fill.fore_color.rgb = fill
    else:
        cell.fill.background()
    cell.margin_left = cell.margin_right = In(0.06)
    cell.margin_top = cell.margin_bottom = In(0.025)
    cell.vertical_anchor = MSO_ANCHOR.MIDDLE
    tf = cell.text_frame
    tf.word_wrap = True
    p = tf.paragraphs[0]
    p.alignment = align
    p.text = ""
    run(p, text, size=size, bold=bold, color=color, font=font)


def table(s, x, y, w, col_w, rows, height=None, header=True, fs=9, hfs=9.5):
    n_r, n_c = len(rows), len(rows[0])
    hh = height or (0.30 * n_r)
    gt = s.shapes.add_table(n_r, n_c, In(x), In(y), In(w), In(hh))
    tbl = gt.table
    tbl.first_row = header
    for i, cw in enumerate(col_w):
        tbl.columns[i].width = In(cw)
    for ri, row in enumerate(rows):
        tbl.rows[ri].height = In(0.26 if ri else 0.30)
        for ci, val in enumerate(row):
            is_h = header and ri == 0
            mono = isinstance(val, str) and val.startswith("`") and val.endswith("`")
            txt = val[1:-1] if mono else val
            style_cell(tbl.cell(ri, ci), txt,
                       size=hfs if is_h else fs,
                       bold=is_h,
                       color=WHITE if is_h else INK,
                       font=MONO if mono else CN,
                       fill=NAVY if is_h else (CARD if ri % 2 == 0 else WHITE))
    return gt


def code_block(s, x, y, w, h, lines, fs=8.5):
    sp = rect(s, x, y, w, h, fill=CODEBG, line=None, adj=0.05)
    tb = tbox(s, x + 0.14, y + 0.10, w - 0.28, h - 0.18)
    tf = tb.text_frame
    for i, ln in enumerate(lines):
        p = para(tf, first=(i == 0), space_after=0.5, line=1.12)
        run(p, ln, font=MONO, size=fs, color=CODEIN)
    return sp


# ============================ 开始 ============================
prs = Presentation()
prs.slide_width, prs.slide_height = In(W), In(H)

# ---------- 1 封面 ----------
s = new_slide(prs, None, None, dark=True)
acc = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(0.62), In(1.62), In(0.055), In(2.0))
acc.fill.solid(); acc.fill.fore_color.rgb = BLUE; acc.line.fill.background(); acc.shadow.inherit = False

tb = tbox(s, 0.92, 1.55, 8.4, 0.62)
p = para(tb.text_frame, first=True)
run(p, "六足机器人 · 软件架构", size=38, bold=True, color=WHITE)

tb = tbox(s, 0.92, 2.22, 8.4, 0.3)
p = para(tb.text_frame, first=True)
run(p, "HEXAPOD ROBOT  /  SOFTWARE ARCHITECTURE", font=MONO, size=11, color=BLUE)

tb = tbox(s, 0.92, 2.72, 8.2, 0.9)
tf = tb.text_frame
p = para(tf, first=True, space_after=4)
run(p, "从一条摇杆输入，到 18 路 PWM 输出的完整链路", size=15, color=RGBColor(0xCB, 0xD5, 0xE1))
p = para(tf)
run(p, "STM32F407VET6  ·  18 × MG996R  ·  2 × PCA9685  ·  三足步态", font=MONO, size=10.5, color=SLATE)

ln = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(0.62), In(4.42), In(8.76), In(0.012))
ln.fill.solid(); ln.fill.fore_color.rgb = RGBColor(0x1E, 0x29, 0x3B)
ln.line.fill.background(); ln.shadow.inherit = False

tb = tbox(s, 0.62, 4.62, 8.7, 0.5)
tf = tb.text_frame
p = para(tf, first=True)
run(p, "田博元    ·    2026.11", size=11.5, color=RGBColor(0x94, 0xA3, 0xB8))
notes(s, "开场一句话交代：这不是一个玩具 demo，是一条从输入到执行器完整闭环的嵌入式系统。"
         "本次只讲架构和关键决策，不讲每一行代码。全场 12 分钟。")

# ---------- 2 硬件拓扑 ----------
s = new_slide(prs, "硬件拓扑", "一条控制指令要跨 4 种物理链路才落到舵机上")

row1 = [("手柄 XInput", ["USB 2.4G 接收器", "slot 0"], BLUE),
        ("bridge · Python", ["50 Hz 打包", "16 字节/帧"], PURPLE),
        ("CH340", ["USB → TTL", "115200 8N1"], BLUE),
        ("USART2", ["接收中断", "1 字节/次"], PURPLE)]
x0, y0, bw, bh, gap = 0.62, 1.42, 1.95, 0.98, 0.33
for i, (h1, body, ac) in enumerate(row1):
    x = x0 + i * (bw + gap)
    card(s, x, y0, bw, bh, h1, body, accent=ac, hsize=10.5, bsize=8.5)
    if i < 3:
        arrow(s, x + bw + 0.02, y0 + bh / 2 - 0.08, 0.26, 0.16)

row2 = [("STM32F407VET6", ["168 MHz · 512K Flash", "128K RAM + 64K CCM"], PURPLE),
        ("I2C1", ["400 kHz", "地址 0x40 / 0x41"], BLUE),
        ("PCA9685 ×2", ["16 路/片 · 50 Hz", "18 路实占"], PURPLE),
        ("MG996R ×18", ["每腿 3 关节", "898–2100 µs"], BLUE)]
y1 = 2.72
for i, (h1, body, ac) in enumerate(row2):
    x = x0 + i * (bw + gap)
    card(s, x, y1, bw, bh, h1, body, accent=ac, hsize=10.5, bsize=8.5)
    if i < 3:
        arrow(s, x + bw + 0.02, y1 + bh / 2 - 0.08, 0.26, 0.16)

down = s.shapes.add_shape(MSO_SHAPE.DOWN_ARROW, In(x0 + 3 * (bw + gap) + bw / 2 - 0.09), In(2.44), In(0.18), In(0.24))
down.fill.solid(); down.fill.fore_color.rgb = RGBColor(0xCB, 0xD5, 0xE1)
down.line.fill.background(); down.shadow.inherit = False

sp = rect(s, 0.62, 3.95, 8.76, 0.72, fill=RGBColor(0xF1, 0xF5, 0xF9), line=BORDER, adj=0.06)
tb = tbox(s, 0.80, 4.04, 8.4, 0.56)
tf = tb.text_frame
p = para(tf, first=True, space_after=2)
run(p, "网页调试台不是另一条路", size=10, bold=True, color=NAVY)
p = para(tf, line=1.2)
run(p, "浏览器 ws://127.0.0.1:8765 → bridge → 同一个 CH340 → 同一个 USART2。只是把 16 字节手柄包换成 8 字节调试包，硬件一行没变。",
    size=9, color=INK)

tb = tbox(s, 0.62, 4.80, 8.76, 0.3)
p = para(tb.text_frame, first=True)
run(p, "★ 断链即刹车：500 ms 收不到包，主循环强制回 STAND —— 绝不允许保持上一帧速度继续走。",
    size=9.5, bold=True, color=AMBER)
notes(s, "强调两点：一是整条链路只有一次 USB 转串口，网页和手柄复用同一条；"
         "二是 PAD_TIMEOUT_MS=500，超时立刻 stand，这是防走丢最重要的一条。")

# ---------- 3 四层架构 ----------
s = new_slide(prs, "软件四层架构", "上层只认物理量，下层只认角度 —— 层间靠结构体和指针隔离")

layers = [
    ("中断层", 1.34, PURPLE, "USART2_IRQHandler → HAL_UART_Receive_IT 单字节 → Pad_FeedByte()",
     "只做一件事：把字节流拼成完整包，校验通过才置标志。不做任何舵机操作（插值会阻塞）。",
     "stm32f4xx_it.c  ·  main.c: Pad_FeedByte()"),
    ("应用层", 2.20, BLUE, "while(1) 主循环：三控制量 → 模式机 STAND / MOVE / DEBUG",
     "手柄与网页输入在这里归一成 v、ω、speed 三个量；断链、急停、30 s 调试超时都在这一层判。",
     "main.c（1011 行）·  模式常量 STAND / MOVE"),
    ("算法层", 3.06, PURPLE, "足端轨迹 → 六腿相位 → 机身调平 → 机体坐标转关节角",
     "GaitTraj 出 (d, Z)；GaitPose 出 (X, Y, Z)；Level_Rotate 调平；Leg_Solve 逆解出三关节角。",
     "leg_gait.c  ·  leg_angle.c  ·  balance.c  ·  PID.c"),
    ("驱动层", 3.92, BLUE, "角度 → tick → I2C 写寄存器 → PWM 脉冲",
     "18 路映射到两片 PCA9685；PCA 没有过渡时间寄存器，因此自己做软件插值 Servo_SyncDeg。",
     "leg_pca.c（368 行）·  Servo_SyncDeg / Servo_Map"),
]
for name, y, ac, claim, detail, files in layers:
    rect(s, 0.62, y, 8.76, 0.74, fill=CARD, line=BORDER, adj=0.06)
    tag = rect(s, 0.62, y, 1.22, 0.74, fill=ac, line=None, adj=0.06)
    tb = tbox(s, 0.62, y, 1.22, 0.74, anchor=MSO_ANCHOR.MIDDLE)
    p = para(tb.text_frame, first=True, align=PP_ALIGN.CENTER)
    run(p, name, size=12, bold=True, color=WHITE)

    tb = tbox(s, 2.00, y + 0.08, 7.22, 0.60)
    tf = tb.text_frame
    p = para(tf, first=True, space_after=2, line=1.1)
    run(p, claim, size=9.5, bold=True, color=NAVY)
    p = para(tf, space_after=1, line=1.15)
    run(p, detail, size=8.5, color=INK)
    p = para(tf)
    run(p, files, font=MONO, size=7.5, color=SLATE)

tb = tbox(s, 0.62, 4.80, 8.76, 0.3)
p = para(tb.text_frame, first=True)
run(p, "依赖方向严格向下：算法层不知道舵机接在 0x40 还是 0x41，驱动层也不知道什么是步态。",
    size=9.5, color=SLATE)
notes(s, "四层。要能回答：调试包进来落在哪一层？——中断层拼包，应用层判模式，算法层被跳过（调试模式不跑步态），驱动层出 PWM。")

# ---------- 4 数据变形 ----------
s = new_slide(prs, "一次输入的完整数据变形", "同一条指令在五层里换了五次形态，每一层都能单独验证")

stages = [
    ("① 字节流", "16 字节 · 'H''X' 0x01 …异或校验", "USART2 中断，1 字节/次", PURPLE),
    ("② 物理量", "pad_nx = −1.0 … +1.0（已过 0.08 死区）", "Pad_FeedByte() 解包 + PAD_DZ", BLUE),
    ("③ 运动量", "gait_v = 20 cm/s · gait_turn = 10 cm", "主循环：速度缩放 0.4~1.0 倍后钳位", PURPLE),
    ("④ 足端坐标", "X, Y, Z —— 每条腿 3 个自由度", "GaitTraj → GaitPose → Level_Rotate", BLUE),
    ("⑤ 关节角 / PWM", "theta1..3_real → tick 184…430", "Leg_Solve 逆解 → Servo_SyncDeg 插值", PURPLE),
]
y = 1.34
for i, (tag, shape_, where, ac) in enumerate(stages):
    rect(s, 0.62, y, 8.76, 0.62, fill=CARD, line=BORDER, adj=0.06)
    bar = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(0.62), In(y + 0.08), In(0.035), In(0.46))
    bar.fill.solid(); bar.fill.fore_color.rgb = ac; bar.line.fill.background(); bar.shadow.inherit = False

    tb = tbox(s, 0.80, y + 0.13, 1.22, 0.36)
    p = para(tb.text_frame, first=True)
    run(p, tag, size=10.5, bold=True, color=ac)

    tb = tbox(s, 2.10, y + 0.07, 4.02, 0.50)
    tf = tb.text_frame
    p = para(tf, first=True, space_after=1)
    run(p, shape_, font=MONO, size=8.5, color=INK)

    tb = tbox(s, 6.24, y + 0.07, 3.02, 0.50)
    tf = tb.text_frame
    p = para(tf, first=True, line=1.1)
    run(p, where, size=8, color=SLATE)
    y += 0.70

tb = tbox(s, 0.62, 4.88, 8.76, 0.34)
p = para(tb.text_frame, first=True)
run(p, "每一层都能单独测：串口抓包验①②，串口打印 cyc= 那行验③，网页单舵机滑块验⑤。",
    size=9.5, color=SLATE)
notes(s, "这页是全场最该记住的一页。考官问「你怎么定位问题」，答案就是从①到⑤逐层验证，"
         "不要一上来就怀疑步态算法。实际排障就是这么排的。")

# ---------- 5 中断层协议 ----------
s = new_slide(prs, "中断层：一种帧头，两种包长", "串口是字节流不是消息流 —— 先对齐，再定长，最后校验")

rows = [
    ["字节", "手柄包（0x01）", "调试包（0x02）"],
    ["0 – 1", "'H' 'X' 帧头", "'H' 'X' 帧头"],
    ["2", "0x01 版本 = 16 字节", "0x02 版本 = 8 字节"],
    ["3", "seq 序号", "cmd：01 全 90 / 02 单舵机 / 03 退出"],
    ["4", "flags 按键位", "servo：0 – 17"],
    ["5 – 10", "vx / vy / omega（int16）", "angle：0 – 180"],
    ["11 – 13", "body / speed", "—"],
    ["15", "异或校验（前 15 字节）", "异或校验（前 7 字节）"],
]
table(s, 0.62, 1.32, 5.55, [0.85, 2.35, 2.35], rows, height=0.30 + 0.245 * 7, fs=8.2, hfs=9)

sp = rect(s, 6.36, 1.32, 3.02, 1.62, fill=CODEBG, line=None, adj=0.05)
tb = tbox(s, 6.50, 1.40, 2.78, 1.46)
tf = tb.text_frame
for i, ln in enumerate([
        "if (rx_len == 0)",
        "  if (b == 'H') buf[i++]=b;",
        "if (rx_len == 1)",
        "  if (b == 'X') buf[i++]=b;",
        "  else if (b != 'H') len = 0;",
        "/* 版本决定还差几个字节 */",
        "if (rx_len == 3) target = …"]):
    p = para(tf, first=(i == 0), space_after=0, line=1.1)
    run(p, ln, font=MONO, size=7.5, color=CODEIN)

tb = tbox(s, 6.36, 3.06, 3.02, 1.60)
tf = tb.text_frame
p = para(tf, first=True, space_after=4)
run(p, "为什么不用定长收", size=10, bold=True, color=NAVY)
p = para(tf, space_after=3, line=1.2)
run(p, "中途插拔线会让字节错位，定长收会永远凑不齐。按 'H''X' 重新对齐，坏包丢掉、下一包自动接上。", size=8.5, color=INK)
p = para(tf, line=1.2)
run(p, "★ 校验不过也重置 rx_len —— 宁可丢一包，不能一直错位。", size=8.5, bold=True, color=AMBER)

tb = tbox(s, 0.62, 4.60, 5.55, 0.5)
tf = tb.text_frame
p = para(tf, first=True, line=1.2)
run(p, "中断里只写标志，不碰舵机：Servo_SyncDeg 是阻塞插值，在 ISR 里跑会把串口接收全堵死。",
    size=8.5, color=INK)
notes(s, "这页讲协议设计。核对一句：16 字节包用 15 字节算异或，8 字节包用 7 字节，代码里是 rx_target-1 统一处理的。"
         "考官若问为什么不用现成协议，答：这个包要能在一个中断里几十微秒解完，不做内存分配。")

# ---------- 6 应用层模式机 ----------
s = new_slide(prs, "应用层：三个模式，一条保命规则", "模式切换只看「有没有人真的操作」，不看「链路在不在」")

modes = [("STAND", "六腿回 X0 / Y0\nZ = −6.0 cm\n机身离地 60 mm", BLUE),
         ("MOVE", "三足步态\n8 帧 × 125 ms\n= 1000 ms / 周期", PURPLE),
         ("DEBUG", "步态全停\n只能网页单舵机调\n30 s 无包自动退", AMBER)]
x0 = 0.62
for i, (nm, body, ac) in enumerate(modes):
    x = x0 + i * 2.90
    rect(s, x, 1.34, 2.60, 1.30, fill=CARD, line=BORDER, adj=0.06)
    hd = rect(s, x, 1.34, 2.60, 0.34, fill=ac, line=None, adj=0.06)
    tb = tbox(s, x, 1.34, 2.60, 0.34, anchor=MSO_ANCHOR.MIDDLE)
    p = para(tb.text_frame, first=True, align=PP_ALIGN.CENTER)
    run(p, nm, font=MONO, size=11.5, bold=True, color=WHITE)
    tb = tbox(s, x + 0.14, 1.76, 2.32, 0.82)
    tf = tb.text_frame
    for j, ln in enumerate(body.split("\n")):
        p = para(tf, first=(j == 0), space_after=1.5, line=1.15)
        run(p, ln, size=8.5, color=INK)

tb = tbox(s, 0.62, 2.86, 8.76, 0.9)
tf = tb.text_frame
p = para(tf, first=True, space_after=4)
run(p, "进入 MOVE 的唯一条件：", size=10.5, bold=True, color=NAVY)
p = para(tf, line=1.25)
run(p, "gait_v ≠ 0 或 gait_turn ≠ 0 —— 也就是摇杆真的推出生死区了。bridge 不管有没有人操作都按 50 Hz 发居中包（等于心跳），那不算操作。",
    size=9, color=INK)

rules = [
    ("断链保命", "500 ms 没包 → 强制 STAND\n绝不允许保持上一帧速度", AMBER),
    ("急停 / 站立", "A 键急停、X 键撑起\n两个都按当急停处理", PURPLE),
    ("上电静默", "没第一条指令前一个 PWM 不发\n舵机松开，保持机械原状", BLUE),
]
for i, (h1, body, ac) in enumerate(rules):
    x = 0.62 + i * 2.96
    card(s, x, 3.84, 2.72, 1.05, h1, body.split("\n"), accent=ac, hsize=9.5, bsize=8)
notes(s, "这页三块：模式机、保命规则、以及今天刚加的上电静默。"
         "上电静默要强调代价：舵机没信号就是松的，机器人会软下去，所以上电时得趴平或架起来。")

# ---------- 7 足端轨迹 ----------
s = new_slide(prs, "算法层 ①：足端轨迹", "支撑相必须匀速，所有「仿生感」只能加在摆动相")

code_block(s, 0.62, 1.32, 5.30, 1.95, [
    "if (s < 0.35f) {            /* 摆动相 */",
    "    u = s / 0.35f;          /* 0 → 1 */",
    "    d = -0.5f * cosf(PI * u);",
    "    Z = Z_STAND + (Z_LIFT - Z_STAND)",
    "        * sinf(PI*u) * sinf(PI*u);",
    "} else {                    /* 支撑相 */",
    "    v = (s - 0.35f) / 0.65f;/* 0 → 1 */",
    "    d = 0.5f - v;           /* 匀速 */",
    "    Z = Z_STAND;",
    "}"], fs=8.2)

notes_right = [
    ("d 是什么", "归一化摆动位置，范围 −0.5 … +0.5；d = 0 时脚在中立位。实际位移 = d × 步幅。", PURPLE),
    ("为什么支撑相用 0.5 − v", "脚踩在地上不动时，机身按固定速度前进。这里做任何缓动，整机都会一顿一顿。", BLUE),
    ("为什么摆动相用 cos", "d = −0.5cos(πu) 是两边慢中间快，看起来像真的抬腿迈步，而不是机械平移。", PURPLE),
    ("Z 为什么用 sin²", "sin² 的起落两端斜率为 0，落地不砸、抬脚不顿。", BLUE),
]
y = 1.32
for h1, body, ac in notes_right:
    rect(s, 6.14, y, 3.24, 0.90, fill=CARD, line=BORDER, adj=0.06)
    bar = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(6.14), In(y + 0.09), In(0.035), In(0.72))
    bar.fill.solid(); bar.fill.fore_color.rgb = ac; bar.line.fill.background(); bar.shadow.inherit = False
    tb = tbox(s, 6.30, y + 0.08, 2.96, 0.76)
    tf = tb.text_frame
    p = para(tf, first=True, space_after=2)
    run(p, h1, size=9, bold=True, color=NAVY)
    p = para(tf, line=1.18)
    run(p, body, size=7.8, color=INK)
    y += 0.98

tb = tbox(s, 0.62, 3.46, 5.30, 1.0)
tf = tb.text_frame
p = para(tf, first=True, space_after=3)
run(p, "实测参数", size=10, bold=True, color=NAVY)
p = para(tf, space_after=2, line=1.2)
run(p, "GAIT_SWING_FRAC = 0.35  ·  GAIT_Z_STAND = −6.0 cm（机身离地 60 mm）  ·  GAIT_Z_LIFT = −1.5 cm（抬腿离地 45 mm）",
    font=MONO, size=7.8, color=INK)
p = para(tf, line=1.2)
run(p, "步幅 12 cm/s 时，单周期前进 12 cm，摆动相 350 ms 内完成抬—前摆—落。", size=8.5, color=SLATE)
notes(s, "核心一句：支撑相匀速是物理约束不是风格选择。"
         "考官问摆动相占比 0.35 怎么来的：占比越大支撑腿越少，超过 0.5 就只有两条腿着地，会翻。")

# ---------- 8 三足相位 ----------
s = new_slide(prs, "算法层 ②：三足相位", "两条腿同时抬就会翻 —— 六条腿锁成两个三角，永远三个着地")

legs = [("前左", 0), ("中左", 1), ("后左", 0), ("前右", 1), ("中右", 0), ("后右", 1)]
bx, bw2 = 1.30, 6.30
y = 1.36
rowh = 0.325
for nm, grp in legs:
    tb = tbox(s, 0.62, y + 0.03, 0.62, 0.24)
    p = para(tb.text_frame, first=True)
    run(p, nm, size=8.5, color=INK, bold=True)
    gtag = tbox(s, 0.62, y + 0.03, 0.62, 0.24)
    # 背景轨道
    rect(s, bx, y, bw2, 0.245, fill=RGBColor(0xEE, 0xF2, 0xF7), line=None, adj=0.2)
    # 相位条
    if grp == 0:
        segs = [(0.0, 0.35, True), (0.35, 1.0, False)]
    else:
        segs = [(0.0, 0.5, False), (0.5, 0.85, True), (0.85, 1.0, False)]
    for a, b, swing in segs:
        wseg = (b - a) * bw2
        rect(s, bx + a * bw2, y, wseg, 0.245,
             fill=PURPLE if swing else RGBColor(0xCB, 0xD5, 0xE1), line=None, adj=0.0)
    lab = tbox(s, bx + 0.10, y + 0.03, 1.4, 0.22)
    p = para(lab.text_frame, first=True)
    run(p, "A 组" if grp == 0 else "B 组", font=MONO, size=8, bold=True,
        color=WHITE if grp == 0 else NAVY)
    y += rowh

# 刻度
for frac, txt in [(0.0, "0"), (0.35, "0.35"), (0.5, "0.5"), (0.85, "0.85"), (1.0, "1")]:
    xt = bx + frac * bw2
    tk = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(xt - 0.004), In(3.32), In(0.008), In(0.07))
    tk.fill.solid(); tk.fill.fore_color.rgb = SLATE; tk.line.fill.background(); tk.shadow.inherit = False
    tb = tbox(s, xt - 0.24, 3.40, 0.48, 0.20)
    p = para(tb.text_frame, first=True, align=PP_ALIGN.CENTER)
    run(p, txt, font=MONO, size=7.5, color=SLATE)

lg = tbox(s, bx, 3.62, 6.3, 0.24)
tf = lg.text_frame
p = para(tf, first=True)
run(p, "■ 摆动相（抬腿）   ", size=8, color=PURPLE)
run(p, "■ 支撑相（着地）   ", size=8, color=SLATE)
run(p, "A / B 相位差 = 0.5 → 永远是 3 抬 3 落", size=8, color=INK, bold=True)

tb = tbox(s, 0.62, 3.98, 8.76, 0.95)
tf = tb.text_frame
p = para(tf, first=True, space_after=3)
run(p, "代码里只有一个字段", size=10, bold=True, color=NAVY)
p = para(tf, space_after=2, line=1.2)
run(p, "leg_cfg[i].grp 为 0 或 1；GaitPose 里 ls = grp ? s + 0.5 : s，超过 1.0 就减 1.0 回绕。",
    font=MONO, size=8, color=INK)
p = para(tf, line=1.2)
run(p, "A 组 = 前左 + 后左 + 中右；B 组 = 中左 + 前右 + 后右。两组互为中心对称，重心永远落在支撑三角内。",
    size=8.5, color=INK)
notes(s, "指着图上说：紫色是抬腿，灰色是着地。任何时刻都恰好三条腿落地，这是三足步态能站稳的根本。"
         "相位差 0.5 就是半个周期，不是随便设的。")

# ---------- 9 运动学 ----------
s = new_slide(prs, "运动学层：从机体坐标到三个关节角", "六条腿装在不同位置、朝不同方向 —— 所以必须先换坐标，再解逆运动学")

code_block(s, 0.62, 1.32, 4.90, 1.70, [
    "void Body_To_Leg(LegMount *leg, float X, Y, Z,",
    "                 float *x, *y, *z)",
    "{",
    "    dx = X - leg->mx;  dy = Y - leg->my;",
    "    r  = sqrtf(dx*dx + dy*dy);",
    "    azi_body = atan2f(dx, dy);",
    "    azi_leg  = azi_body - deg_to_rad(leg->psi);",
    "    *x = r * sinf(azi_leg);",
    "    *y = r * cosf(azi_leg);",
    "    *z = Z - leg->mz;",
    "}"], fs=7.8)

rows = [["段", "长度 (cm)", "含义"],
        ["`L1`", "4.3", "髋段（J1 转轴到 J2）"],
        ["`L2`", "7.4", "大腿（J2 到 J3）"],
        ["`L3`", "12.3", "小腿（J3 到足端）"]]
table(s, 5.72, 1.32, 3.66, [0.62, 0.92, 2.12], rows, height=0.30 + 0.26 * 3, fs=8.5, hfs=9)

tb = tbox(s, 5.72, 2.46, 3.66, 0.95)
tf = tb.text_frame
p = para(tf, first=True, space_after=3)
run(p, "安装参数（每条腿一套）", size=9.5, bold=True, color=NAVY)
p = para(tf, space_after=2, line=1.2)
run(p, "mx / my / mz = J1 转轴在机体系的位置；psi = 安装方位角（前左 45°、中 0°、后左 −45°）",
    size=8, color=INK)
p = para(tf, line=1.2)
run(p, "六条腿 L1/L2/L3 完全相同，只有 psi 左右镜像。", size=8, color=SLATE)

steps = [("① 减基座", "把机体坐标平移到这条腿自己的原点", PURPLE),
         ("② 转方位", "绕 Z 轴减掉 psi，统一成「正前方」", BLUE),
         ("③ 解 IK", "Leg_IK(x,y,z,L1,L2,L3) 出 theta1/2/3", PURPLE),
         ("④ 转实际角", "减安装偏置 → theta_real → tick", BLUE)]
y = 3.30
for i, (h1, body, ac) in enumerate(steps):
    rect(s, 0.62 + i * 2.22, y, 2.06, 0.72, fill=CARD, line=BORDER, adj=0.06)
    tb = tbox(s, 0.74 + i * 2.22, y + 0.07, 1.86, 0.60)
    tf = tb.text_frame
    p = para(tf, first=True, space_after=1)
    run(p, h1, size=8.5, bold=True, color=ac)
    p = para(tf, line=1.15)
    run(p, body, size=7.5, color=INK)

tb = tbox(s, 0.62, 4.16, 8.76, 0.7)
tf = tb.text_frame
p = para(tf, first=True, line=1.25)
run(p, "★ 逆解结果是「关节角」，不是「舵机角」。theta1/2/3 是几何角，theta1_real/2_real/3_real 才是扣掉舵机安装偏置、能直接写进 PCA9685 的值。"
        "这两套值在 LegAngle 结构体里分开存，混用就是腿装反。", size=9, color=INK)
notes(s, "这页最容易被问：为什么不能直接用机体坐标算 IK？因为六条腿朝向不同，"
         "前左 psi=45，中 0，后左 −45，不先转方位角，J1 永远算错。")

# ---------- 10 驱动层 ----------
s = new_slide(prs, "驱动层：PCA9685 没有「过渡时间」", "总线舵机板会自动规划梯形速度，PCA9685 只会立刻跳 —— 所以插值得自己做")

rows = [["servo id", "PCA 地址", "通道", "腿 / 关节"],
        ["0 – 8", "0x40", "0 – 8", "前左 / 中左 / 后左"],
        ["9 – 17", "0x41", "0 – 8", "前右 / 中右 / 后右"]]
table(s, 0.62, 1.32, 4.30, [0.92, 0.88, 0.72, 1.78], rows, height=0.30 + 0.26 * 2, fs=8.5, hfs=9)

code_block(s, 0.62, 2.22, 4.30, 1.32, [
    "/* 0° → 184 tick (898 µs) */",
    "/* 90° → 307 tick (1498 µs) */",
    "/* 180° → 430 tick (2100 µs) */",
    "tick = 184 + deg * (430-184) / 180;"], fs=8)

code_block(s, 5.10, 1.32, 4.28, 2.22, [
    "void Servo_SyncDeg(id[], deg[], n, ms)",
    "{",
    "    if (!s_armed) return;   /* 上电静默 */",
    "    steps = ms / SERVO_STEP_MS;",
    "    for (s = 1; s <= steps; s++) {",
    "        out = start + (tgt-start)*s/steps;",
    "        for (i…) Servo_SetTickNow(id[i], out);",
    "        HAL_Delay(SERVO_STEP_MS);",
    "    }",
    "}"], fs=7.8)

tb = tbox(s, 5.10, 3.66, 4.28, 0.95)
tf = tb.text_frame
p = para(tf, first=True, space_after=3)
run(p, "版本差异（这是移植的核心难点）", size=9.5, bold=True, color=NAVY)
p = para(tf, line=1.2)
run(p, "原版发给总线舵机板一条字符串，ms 是「舵机自己的运动时间」；PCA9685 版必须软件分步写，ms 变成「我循环多久」。"
        "上层调用点只改了一个数：110 → 整帧时间。", size=8, color=INK)

tb = tbox(s, 0.62, 3.70, 4.30, 0.95)
tf = tb.text_frame
p = para(tf, first=True, space_after=3)
run(p, "首次调用的坑", size=9.5, bold=True, color=NAVY)
p = para(tf, space_after=2, line=1.2)
run(p, "上电时 s_cur_tick 是垃圾值。第一次必须直接跳过去并置 s_ready，否则会从初值慢慢爬 —— 看起来就是「腿在抽搐」。",
    size=8, color=INK)
p = para(tf, line=1.2)
run(p, "★ 所以上电静默闸门放在这里：没收到指令，一个脉冲都不发。", size=8, bold=True, color=AMBER)
notes(s, "这页回答「为什么改驱动那么麻烦」。核心是 PCA9685 无过渡寄存器，"
         "还有首次调用的 s_ready 标志，这两条都是踩过的坑。")

# ---------- 11 参数表 ----------
s = new_slide(prs, "关键参数与影响面", "每个数字改动的后果都实测过 —— 表格左边是旋钮，右边是代价")

rows = [["参数", "值", "改了会怎样"],
        ["`GAIT_CYCLE_MS`", "1000 ms", "8 帧 × 125 ms。调小步频变快，但舵机跟不上，腿会拖"],
        ["`GAIT_SWING_FRAC`", "0.35", "摆动相占比。超过 0.5 只剩两条腿着地，会翻"],
        ["`GAIT_Z_STAND`", "−6.0 cm", "机身离地 60 mm。抬高腿伸展更直，但力矩变差"],
        ["`GAIT_Z_LIFT`", "−1.5 cm", "抬腿离地 45 mm。太低刮地，太高一个周期来不及"],
        ["`GAIT_V_MAX`", "20 cm/s", "步幅上限。超了前后腿会打架"],
        ["`GAIT_TURN_MAX`", "10 cm", "转弯半径上限"],
        ["`PAD_DEADZONE`", "0.08", "摇杆死区。必须压成精确 0.0f，否则手没碰杆腿在迈"],
        ["`PAD_TIMEOUT_MS`", "500 ms", "断链判据。太长车会走丢，太短会误刹"],
        ["`DBG_IDLE_MS`", "30000 ms", "调试模式自动退出，防止人走了机器人僵在那儿"],
        ["`SERVO_TICK_MIN/MAX`", "184 / 430", "898 – 2100 µs。超出范围舵机撞限位堵转烧掉"]]
gt = table(s, 0.62, 1.30, 8.76, [1.86, 1.28, 5.62], rows, height=0.30 + 0.235 * 9, fs=7.8, hfs=8.5)

tb = tbox(s, 0.62, 4.86, 8.76, 0.34)
p = para(tb.text_frame, first=True)
run(p, "ROM：Code 27 080 B + RO-data 1 252 B，共占 512 KB Flash 的 5.5%　|　RAM：RW 16 B + ZI 2 296 B ≈ 128 KB 的 1.8%",
    size=8.5, color=SLATE)
notes(s, "这页给考官挑刺用的，每个参数都答得出后果。"
         "资源数字来自 Keil 链接输出 Program Size 那一行，不是估的。"
         "Flash 分母 512 KB，RAM 分母按 128 KB 主 SRAM 算（另有 64 KB CCM，DMA 不可达）。")

# ---------- 12 坑与状态 ----------
s = new_slide(prs, "踩过的坑与当前状态", "六个坑里有五个是「照抄上游代码不成立」带来的")

pits = [
    ("PCA9685 无过渡寄存器", "原版靠舵机板内部规划，换成 PCA 后必须软件插值", AMBER),
    ("首次调用会抽搐", "s_cur_tick 上电是垃圾值，第一次必须跳变并置 s_ready", AMBER),
    ("list 声明成 [9] 越界", "gait_init 只用 0–8，leg_gait 要用满 0–17，必须声明 [18]", PURPLE),
    ("摇杆居中腿还在迈", "死区要压成精确 0.0f，且只有非零才进 MOVE", PURPLE),
    ("断链保持速度 = 走丢", "拔线后仍按上一帧速度走 —— 已改为强制 STAND", BLUE),
    ("上电猛抽一下", "gait_init 把 18 路拽到中位且首次是跳变 → 加 Servo_Arm 闸门", BLUE),
]
y = 1.32
for i, (h1, body, ac) in enumerate(pits):
    col = i % 2
    row = i // 2
    x = 0.62 + col * 4.46
    yy = y + row * 0.72
    rect(s, x, yy, 4.30, 0.62, fill=CARD, line=BORDER, adj=0.06)
    bar = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, In(x), In(yy + 0.07), In(0.035), In(0.48))
    bar.fill.solid(); bar.fill.fore_color.rgb = ac; bar.line.fill.background(); bar.shadow.inherit = False
    tb = tbox(s, x + 0.14, yy + 0.05, 4.02, 0.54)
    tf = tb.text_frame
    p = para(tf, first=True, space_after=1)
    run(p, h1, size=8.8, bold=True, color=NAVY)
    p = para(tf, line=1.12)
    run(p, body, size=7.5, color=INK)

sp = rect(s, 0.62, 3.62, 8.76, 1.28, fill=RGBColor(0xF1, 0xF5, 0xF9), line=BORDER, adj=0.05)
tb = tbox(s, 0.82, 3.72, 8.4, 1.10)
tf = tb.text_frame
p = para(tf, first=True, space_after=4)
run(p, "当前状态", size=10.5, bold=True, color=NAVY)
p = para(tf, space_after=2, line=1.2)
run(p, "✓ 步态链路完整：手柄 → bridge → 串口 → 三足步态 → 18 路 PWM　　✓ 网页调试台已打通（ping / all90 / 单舵机均回显确认）",
    size=8.5, color=INK)
p = para(tf, space_after=2, line=1.2)
run(p, "✓ 上电静默已实现并编译通过（Code 27 080 B，0 error 0 warning）　　○ 待烧录：SWD 报 Get IDCODE error，等重新插好接线",
    size=8.5, color=INK)
p = para(tf, line=1.2)
run(p, "○ 未做：IMU 闭环（jy61p 仍为 stub）、里程计上报、坡面自适应", size=8.5, color=SLATE)
notes(s, "收尾：先讲坑，再讲状态，最后留一句诚实的未做项。"
         "考官最认这种——自己先说出没做的，比被问出来强。")

out = os.path.join(os.path.expanduser("~"), "Desktop", "六足机器人-软件架构.pptx")
prs.save(out)
print("SAVED:", out)
print("slides:", len(prs.slides.__iter__.__self__._sldIdLst))
