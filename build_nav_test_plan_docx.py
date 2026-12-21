"""Build a formatted Word version of the dynamic-radar navigation test plan.

Reads the Markdown deliverable on the Desktop and writes a matching .docx beside it.
Usage (bundled Python): python build_nav_test_plan_docx.py
"""

from __future__ import annotations

import re
from pathlib import Path

from docx import Document
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_ROW_HEIGHT_RULE, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

SRC = Path(r"C:\Users\11832\Desktop\动态雷达导航实车测试方案-20261221.md")
OUT = SRC.with_suffix(".docx")

FONT = "微软雅黑"
MONO = "Consolas"
DARK = (0x1F, 0x3A, 0x5F)
MID_BLUE = (0x1F, 0x4E, 0x79)
GREY = (0x59, 0x59, 0x59)
CODE_RED = (0x8B, 0x2E, 0x2E)

USABLE_WIDTH_CM = 17.6


def set_run_font(run, name=FONT, size=10.5, bold=False, italic=False, color=None):
    run.font.name = name
    run.font.bold = bold
    run.font.italic = italic
    run.font.size = Pt(size)
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    rfonts.set(qn("w:ascii"), name)
    rfonts.set(qn("w:hAnsi"), name)
    rfonts.set(qn("w:eastAsia"), FONT)
    rfonts.set(qn("w:cs"), name)
    if color is not None:
        run.font.color.rgb = RGBColor(*color)


INLINE_RE = re.compile(r"(\*\*[^*]+\*\*|`[^`]+`)")


def add_inline(paragraph, text, size=10.5, color=None, bold=False):
    """Add Markdown-style **bold** and `code` spans to a paragraph."""
    for part in INLINE_RE.split(text):
        if not part:
            continue
        if part.startswith("**") and part.endswith("**") and len(part) > 4:
            run = paragraph.add_run(part[2:-2])
            set_run_font(run, size=size, bold=True, color=color)
        elif part.startswith("`") and part.endswith("`") and len(part) > 2:
            run = paragraph.add_run(part[1:-1])
            set_run_font(run, name=MONO, size=max(size - 0.7, 8), bold=bold, color=color or CODE_RED)
        else:
            run = paragraph.add_run(part)
            set_run_font(run, size=size, bold=bold, color=color)


def shade_cell(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    tc_pr.append(shd)


def set_cell_margins(cell, top=55, start=90, bottom=55, end=90):
    tc_pr = cell._tc.get_or_add_tcPr()
    mar = OxmlElement("w:tcMar")
    for tag, val in (("top", top), ("start", start), ("bottom", bottom), ("end", end)):
        node = OxmlElement(f"w:{tag}")
        node.set(qn("w:w"), str(val))
        node.set(qn("w:type"), "dxa")
        mar.append(node)
    tc_pr.append(mar)


def repeat_header(row):
    tr_pr = row._tr.get_or_add_trPr()
    node = OxmlElement("w:tblHeader")
    node.set(qn("w:val"), "true")
    tr_pr.append(node)


def no_split(row):
    tr_pr = row._tr.get_or_add_trPr()
    node = OxmlElement("w:cantSplit")
    node.set(qn("w:val"), "true")
    tr_pr.append(node)


def set_fixed_layout(table):
    tbl_pr = table._tbl.tblPr
    layout = OxmlElement("w:tblLayout")
    layout.set(qn("w:type"), "fixed")
    tbl_pr.append(layout)


def add_bottom_border(paragraph, color="2E74B5", size=8, space=3):
    p_pr = paragraph._p.get_or_add_pPr()
    pbdr = OxmlElement("w:pBdr")
    bottom = OxmlElement("w:bottom")
    bottom.set(qn("w:val"), "single")
    bottom.set(qn("w:sz"), str(size))
    bottom.set(qn("w:space"), str(space))
    bottom.set(qn("w:color"), color)
    pbdr.append(bottom)
    p_pr.append(pbdr)


def add_field(paragraph, instruction, placeholder="1", size=8.2, color=GREY):
    def field_run(kind=None, text=None):
        run = paragraph.add_run()
        set_run_font(run, size=size, color=color)
        if kind:
            node = OxmlElement("w:fldChar")
            node.set(qn("w:fldCharType"), kind)
            run._r.append(node)
        elif text is not None:
            node = OxmlElement("w:instrText")
            node.set(qn("xml:space"), "preserve")
            node.text = f" {text} "
            run._r.append(node)
        return run

    field_run("begin")
    field_run(text=instruction)
    field_run("separate")
    run = paragraph.add_run(placeholder)
    set_run_font(run, size=size, color=color)
    field_run("end")


def style_document(doc):
    normal = doc.styles["Normal"]
    normal.font.name = FONT
    normal.font.size = Pt(10.5)
    rpr = normal.element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    rfonts.set(qn("w:ascii"), FONT)
    rfonts.set(qn("w:hAnsi"), FONT)
    rfonts.set(qn("w:eastAsia"), FONT)
    pf = normal.paragraph_format
    pf.space_after = Pt(4)
    pf.space_before = Pt(0)
    pf.line_spacing = 1.25

    for name, size, color, before, after in (
        ("Heading 1", 15.5, DARK, 15, 6),
        ("Heading 2", 12.5, MID_BLUE, 10, 4),
    ):
        st = doc.styles[name]
        st.font.name = FONT
        st.font.size = Pt(size)
        st.font.bold = True
        st.font.color.rgb = RGBColor(*color)
        rpr = st.element.get_or_add_rPr()
        rfonts = rpr.rFonts
        if rfonts is None:
            rfonts = OxmlElement("w:rFonts")
            rpr.insert(0, rfonts)
        rfonts.set(qn("w:ascii"), FONT)
        rfonts.set(qn("w:hAnsi"), FONT)
        rfonts.set(qn("w:eastAsia"), FONT)
        pf = st.paragraph_format
        pf.space_before = Pt(before)
        pf.space_after = Pt(after)
        pf.keep_with_next = True
        pf.line_spacing = 1.15


def add_spacer(doc, size=4):
    p = doc.add_paragraph()
    p.paragraph_format.space_before = Pt(0)
    p.paragraph_format.space_after = Pt(0)
    p.paragraph_format.line_spacing = 0.6
    run = p.add_run("")
    set_run_font(run, size=size)


def add_heading(doc, text, level):
    p = doc.add_paragraph(style=f"Heading {level}")
    if level == 1:
        add_inline(p, text, size=15.5, color=DARK, bold=True)
        add_bottom_border(p, color="2E74B5", size=6, space=3)
        if text.startswith("4. "):
            p.paragraph_format.page_break_before = True
    else:
        add_inline(p, text, size=12.5, color=MID_BLUE, bold=True)


def add_paragraph(doc, text, size=10.5):
    p = doc.add_paragraph()
    add_inline(p, text, size=size)
    return p


def add_bullet(doc, text, size=10.5):
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.left_indent = Cm(0.62)
    pf.first_line_indent = Cm(-0.42)
    pf.space_after = Pt(2.5)
    pf.line_spacing = 1.22
    r = p.add_run("• ")
    set_run_font(r, size=size, color=MID_BLUE, bold=True)
    add_inline(p, text, size=size)


def add_numbered(doc, number, text, size=10.5):
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.left_indent = Cm(0.62)
    pf.first_line_indent = Cm(-0.5)
    pf.space_after = Pt(2.5)
    pf.line_spacing = 1.22
    r = p.add_run(f"{number}. ")
    set_run_font(r, size=size, color=MID_BLUE, bold=True)
    add_inline(p, text, size=size)


def add_code_block(doc, code):
    table = doc.add_table(rows=1, cols=1)
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    set_fixed_layout(table)
    table.columns[0].width = Cm(USABLE_WIDTH_CM)
    cell = table.cell(0, 0)
    cell.width = Cm(USABLE_WIDTH_CM)
    shade_cell(cell, "F4F6F8")
    set_cell_margins(cell, top=70, start=130, bottom=70, end=130)
    no_split(table.rows[0])
    lines = code.splitlines() or [""]
    for idx, line in enumerate(lines):
        p = cell.paragraphs[0] if idx == 0 else cell.add_paragraph()
        pf = p.paragraph_format
        pf.space_before = Pt(0)
        pf.space_after = Pt(0)
        pf.line_spacing = 1.02
        run = p.add_run(line if line else " ")
        set_run_font(run, name=MONO, size=8.6, color=(0x1F, 0x2D, 0x3D))
    add_spacer(doc, 5)


def add_callout(doc, lines):
    content = [ln[1:].lstrip() if ln.startswith(">") else ln for ln in lines]
    title = content[0] if content and not content[0].startswith("- ") else ""
    bullets = [ln[2:].strip() for ln in content if ln.startswith("- ")]
    table = doc.add_table(rows=1, cols=1)
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.style = "Table Grid"
    table.autofit = False
    set_fixed_layout(table)
    table.columns[0].width = Cm(USABLE_WIDTH_CM)
    cell = table.cell(0, 0)
    cell.width = Cm(USABLE_WIDTH_CM)
    shade_cell(cell, "EAF2F8")
    set_cell_margins(cell, top=85, start=130, bottom=85, end=130)
    no_split(table.rows[0])
    first = cell.paragraphs[0]
    first.paragraph_format.space_before = Pt(0)
    first.paragraph_format.space_after = Pt(3)
    if title:
        add_inline(first, title, size=11.3, color=DARK, bold=True)
    for idx, text in enumerate(bullets):
        p = cell.add_paragraph() if (title or idx > 0) else first
        pf = p.paragraph_format
        pf.left_indent = Cm(0.42)
        pf.first_line_indent = Cm(-0.32)
        pf.space_before = Pt(0)
        pf.space_after = Pt(2.2)
        pf.line_spacing = 1.18
        r = p.add_run("• ")
        set_run_font(r, size=9.7, color=MID_BLUE, bold=True)
        add_inline(p, text, size=9.7)
    add_spacer(doc, 4)


def split_table_row(line):
    return [c.strip() for c in line.strip().strip("|").split("|")]


def is_separator(cells):
    return all(cell and set(cell) <= set("-: ") for cell in cells)


def widths_for(headers):
    n = len(headers)
    if headers == ["项目", "当前值 / 约定"]:
        return [3.6, 14.0]
    if n == 4 and headers[0] == "状态":
        return [1.5, 2.7, 5.4, 8.0]
    if headers == ["项目", "记录"]:
        return [6.3, 11.3]
    if n == 4 and headers[0] == "关卡":
        return [3.8, 2.2, 7.8, 3.8]
    if headers == ["项目", "期望/范围", "实测", "备注"]:
        return [6.4, 5.6, 2.8, 2.8]
    if n == 3 and headers[0].startswith("现象"):
        return [5.9, 5.0, 6.7]
    return [USABLE_WIDTH_CM / n] * n


def add_md_table(doc, raw_rows):
    headers = split_table_row(raw_rows[0])
    data_rows = []
    for raw in raw_rows[1:]:
        cells = split_table_row(raw)
        if is_separator(cells):
            continue
        if len(cells) != len(headers):
            raise ValueError(f"Table row has {len(cells)} cells, expected {len(headers)}: {raw[:120]!r}")
        data_rows.append(cells)
    widths = widths_for(headers)
    table = doc.add_table(rows=1, cols=len(headers))
    table.style = "Table Grid"
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    set_fixed_layout(table)
    for j, w in enumerate(widths):
        table.columns[j].width = Cm(w)

    hdr = table.rows[0]
    repeat_header(hdr)
    no_split(hdr)
    for j, text in enumerate(headers):
        cell = hdr.cells[j]
        cell.width = Cm(widths[j])
        cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
        set_cell_margins(cell)
        shade_cell(cell, "1F3A5F")
        p = cell.paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(1)
        p.paragraph_format.space_after = Pt(1)
        p.paragraph_format.line_spacing = 1.1
        add_inline(p, text, size=9.4, color=(0xFF, 0xFF, 0xFF), bold=True)

    for i, row_values in enumerate(data_rows):
        row = table.add_row()
        row.height = Cm(0.62)
        row.height_rule = WD_ROW_HEIGHT_RULE.AT_LEAST
        no_split(row)
        for j, text in enumerate(row_values):
            cell = row.cells[j]
            cell.width = Cm(widths[j])
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER if j == 0 else WD_CELL_VERTICAL_ALIGNMENT.TOP
            set_cell_margins(cell)
            if i % 2 == 1:
                shade_cell(cell, "F2F7FB")
            p = cell.paragraphs[0]
            p.paragraph_format.space_before = Pt(1)
            p.paragraph_format.space_after = Pt(1)
            p.paragraph_format.line_spacing = 1.12
            add_inline(p, text, size=9.3, bold=(j == 0))
    add_spacer(doc, 6)


def build():
    markdown = SRC.read_text(encoding="utf-8-sig")
    lines = markdown.splitlines()

    doc = Document()
    style_document(doc)
    props = doc.core_properties
    props.title = "动态雷达导航实车测试方案"
    props.subject = "MID-360 yaw-only 动态雷达导航首轮实车测试"
    props.author = "DSH"
    props.keywords = "哨兵, MID-360, 动态雷达, yaw-only, 实车测试"

    section = doc.sections[0]
    section.page_width = Cm(21.0)
    section.page_height = Cm(29.7)
    section.left_margin = Cm(1.7)
    section.right_margin = Cm(1.7)
    section.top_margin = Cm(1.55)
    section.bottom_margin = Cm(1.45)
    section.header_distance = Cm(0.75)
    section.footer_distance = Cm(0.7)

    header_p = section.header.paragraphs[0]
    header_p.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    hr = header_p.add_run("联盟赛哨兵  ·  MID-360 yaw-only 动态雷达导航")
    set_run_font(hr, size=8, color=(0x7F, 0x7F, 0x7F))
    add_bottom_border(header_p, color="BFBFBF", size=4, space=3)

    footer_p = section.footer.paragraphs[0]
    footer_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    fr = footer_p.add_run("动态雷达导航实车测试方案  v1.0（首轮）  ·  2026-12-21  ·  第 ")
    set_run_font(fr, size=8.2, color=GREY)
    add_field(footer_p, "PAGE")
    fr2 = footer_p.add_run(" 页 / 共 ")
    set_run_font(fr2, size=8.2, color=GREY)
    add_field(footer_p, "NUMPAGES")
    fr3 = footer_p.add_run(" 页")
    set_run_font(fr3, size=8.2, color=GREY)

    i = 0
    n = len(lines)
    while i < n:
        line = lines[i]
        stripped = line.strip()
        if not stripped:
            i += 1
            continue
        if stripped == "---":
            i += 1
            continue
        if stripped.startswith("```"):
            i += 1
            buf = []
            while i < n and not lines[i].strip().startswith("```"):
                buf.append(lines[i])
                i += 1
            i += 1  # closing fence
            add_code_block(doc, "\n".join(buf))
            continue
        if stripped.startswith("|"):
            raw = []
            while i < n and lines[i].strip().startswith("|"):
                raw.append(lines[i].strip())
                i += 1
            add_md_table(doc, raw)
            continue
        if stripped.startswith(">"):
            raw = []
            while i < n and lines[i].strip().startswith(">"):
                raw.append(lines[i].strip())
                i += 1
            add_callout(doc, raw)
            continue
        if stripped.startswith("### "):
            add_heading(doc, stripped[4:].strip(), 2)
            i += 1
            continue
        if stripped.startswith("## "):
            add_heading(doc, stripped[3:].strip(), 1)
            i += 1
            continue
        if stripped.startswith("# "):
            title_p = doc.add_paragraph()
            title_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            title_p.paragraph_format.space_before = Pt(2)
            title_p.paragraph_format.space_after = Pt(4)
            add_inline(title_p, stripped[2:].strip(), size=22, color=DARK, bold=True)
            i += 1
            continue
        if stripped.startswith("- "):
            add_bullet(doc, stripped[2:].strip())
            i += 1
            continue
        m = re.match(r"^(\d+)\.\s+(.*)$", stripped)
        if m:
            add_numbered(doc, m.group(1), m.group(2))
            i += 1
            continue
        # paragraph (join consecutive plain lines until a block starts)
        buf = [stripped]
        i += 1
        while i < n:
            nxt = lines[i].strip()
            if not nxt or nxt == "---" or nxt.startswith(("```", "|", ">", "# ", "## ", "### ", "- ")):
                break
            if re.match(r"^(\d+)\.\s+", nxt):
                break
            buf.append(nxt)
            i += 1
        text = " ".join(buf)
        if text.startswith("**版本：**"):
            p = doc.add_paragraph()
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p.paragraph_format.space_after = Pt(10)
            add_inline(p, text, size=9.2, color=GREY)
        else:
            add_paragraph(doc, text)

    OUT.parent.mkdir(parents=True, exist_ok=True)
    doc.save(OUT)
    print(f"Wrote {OUT}")
    print(f"Paragraphs: {len(doc.paragraphs)}; tables: {len(doc.tables)}")


if __name__ == "__main__":
    build()
