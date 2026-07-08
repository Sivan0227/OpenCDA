"""Build a Chinese dissertation-style DOCX result chapter for GFS experiments."""

import argparse
import csv
import json
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Inches, Pt, RGBColor


POLICY_LABEL_ZH = {
    "trained_gfs": "训练后 GFS-FSM",
    "brake_only_decel6": "全收缩 FSM 6.0 m/s²",
    "fixed_fsm_3p6": "固定阈值 FSM 3.6 m/s²",
    "ordinary_idm_no_compression": "普通 IDM 无车队压缩",
    "full_dissolution_decel0p5": "全解散 FSM 0.5 m/s²",
}

POLICY_ORDER = [
    "trained_gfs",
    "brake_only_decel6",
    "fixed_fsm_3p6",
    "ordinary_idm_no_compression",
    "full_dissolution_decel0p5",
]


def _read_csv(path):
    with open(path, "r", newline="", encoding="utf-8") as csv_file:
        return list(csv.DictReader(csv_file))


def _to_float(value, default=None):
    if value in ("", None):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _fmt(value, digits=4):
    value = _to_float(value)
    if value is None:
        return ""
    if abs(value) >= 100:
        return f"{value:.2f}"
    return f"{value:.{digits}f}"


def _fmt_pct(value):
    value = _to_float(value)
    return "" if value is None else f"{value:.2f}%"


def _policy_sort_key(row):
    policy = row.get("policy", "")
    try:
        return POLICY_ORDER.index(policy)
    except ValueError:
        return len(POLICY_ORDER)


def _set_run_font(run, font_name="宋体", size=None, bold=None, color=None):
    run.font.name = font_name
    run._element.rPr.rFonts.set(qn("w:eastAsia"), font_name)
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if color is not None:
        run.font.color.rgb = RGBColor.from_string(color)


def _set_cell_text(cell, text, bold=False, size=9, align=WD_ALIGN_PARAGRAPH.CENTER):
    cell.text = ""
    paragraph = cell.paragraphs[0]
    paragraph.alignment = align
    run = paragraph.add_run(str(text))
    _set_run_font(run, size=size, bold=bold)
    cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER


def _shade_cell(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shading = OxmlElement("w:shd")
    shading.set(qn("w:fill"), fill)
    tc_pr.append(shading)


def _set_cell_margins(cell, top=80, start=90, bottom=80, end=90):
    tc = cell._tc
    tc_pr = tc.get_or_add_tcPr()
    tc_mar = tc_pr.first_child_found_in("w:tcMar")
    if tc_mar is None:
        tc_mar = OxmlElement("w:tcMar")
        tc_pr.append(tc_mar)
    for margin, value in {
        "top": top,
        "start": start,
        "bottom": bottom,
        "end": end,
    }.items():
        node = tc_mar.find(qn(f"w:{margin}"))
        if node is None:
            node = OxmlElement(f"w:{margin}")
            tc_mar.append(node)
        node.set(qn("w:w"), str(value))
        node.set(qn("w:type"), "dxa")


def _style_table(table, header_fill="E8EEF5"):
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.style = "Table Grid"
    for row_idx, row in enumerate(table.rows):
        for cell in row.cells:
            _set_cell_margins(cell)
            if row_idx == 0:
                _shade_cell(cell, header_fill)


def _add_paragraph(doc, text, first_line=True):
    paragraph = doc.add_paragraph()
    paragraph.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    paragraph.paragraph_format.line_spacing = 1.5
    paragraph.paragraph_format.space_after = Pt(6)
    if first_line:
        paragraph.paragraph_format.first_line_indent = Pt(24)
    run = paragraph.add_run(text)
    _set_run_font(run, size=12)
    return paragraph


def _add_caption(doc, text):
    paragraph = doc.add_paragraph()
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    paragraph.paragraph_format.space_after = Pt(6)
    run = paragraph.add_run(text)
    _set_run_font(run, size=10, bold=False)
    return paragraph


def _add_heading(doc, text, level):
    paragraph = doc.add_heading(level=level)
    paragraph.alignment = WD_ALIGN_PARAGRAPH.LEFT
    run = paragraph.add_run(text)
    if level == 1:
        _set_run_font(run, "黑体", 16, True, "000000")
    elif level == 2:
        _set_run_font(run, "黑体", 14, True, "000000")
    else:
        _set_run_font(run, "黑体", 12, True, "000000")
    return paragraph


def _add_figure(doc, image_path, caption, width_inches=6.1):
    image_path = Path(image_path)
    if not image_path.exists():
        _add_paragraph(doc, f"图像文件缺失：{image_path}", first_line=False)
        return
    paragraph = doc.add_paragraph()
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = paragraph.add_run()
    run.add_picture(str(image_path), width=Inches(width_inches))
    _add_caption(doc, caption)


def _summary_lookup(summary_rows):
    return {row.get("policy", ""): row for row in summary_rows}


def _mean_case_value(case_rows, policy, key):
    values = [
        _to_float(row.get(key))
        for row in case_rows
        if row.get("policy") == policy
    ]
    values = [value for value in values if value is not None]
    return sum(values) / len(values) if values else None


def _best_worst_cases(case_rows):
    grouped = {}
    for row in case_rows:
        grouped.setdefault(row.get("case_id", ""), {})[row.get("policy", "")] = row
    comparisons = []
    for case_id, policies in grouped.items():
        baseline = policies.get("fixed_fsm_3p6")
        trained = policies.get("trained_gfs")
        if not baseline or not trained:
            continue
        baseline_cost = _to_float(baseline.get("total_cost"))
        trained_cost = _to_float(trained.get("total_cost"))
        if baseline_cost in (None, 0) or trained_cost is None:
            continue
        comparisons.append({
            "case_id": case_id,
            "flow": baseline.get("flow", ""),
            "ttc": baseline.get("ttc_threshold", ""),
            "improvement": (baseline_cost - trained_cost) / baseline_cost * 100.0,
            "baseline": baseline_cost,
            "trained": trained_cost,
        })
    if not comparisons:
        return {}, {}
    return max(comparisons, key=lambda row: row["improvement"]), min(
        comparisons,
        key=lambda row: row["improvement"],
    )


def _add_summary_table(doc, summary_rows):
    _add_caption(doc, "表 1 不同策略平均成本对比")
    table = doc.add_table(rows=1, cols=7)
    headers = [
        "策略",
        "工况数",
        "总成本",
        "纵向成本",
        "等待成本",
        "横向舒适成本",
        "相对固定 FSM 改善",
    ]
    for cell, header in zip(table.rows[0].cells, headers):
        _set_cell_text(cell, header, bold=True, size=8)
    for row in sorted(summary_rows, key=_policy_sort_key):
        cells = table.add_row().cells
        values = [
            POLICY_LABEL_ZH.get(row.get("policy", ""), row.get("policy", "")),
            row.get("case_count", ""),
            _fmt(row.get("mean_total_cost")),
            _fmt(row.get("mean_J_lon")),
            _fmt(row.get("mean_J_wait")),
            _fmt(row.get("mean_J_lat_comfort")),
            _fmt_pct(row.get("improvement_vs_baseline_pct")),
        ]
        for idx, value in enumerate(values):
            _set_cell_text(
                cells[idx],
                value,
                size=8,
                align=WD_ALIGN_PARAGRAPH.LEFT if idx == 0 else WD_ALIGN_PARAGRAPH.CENTER,
            )
    _style_table(table)


def _add_case_matrix_table(doc, case_rows):
    _add_caption(doc, "表 2 九工况总成本矩阵")
    grouped = {}
    for row in case_rows:
        grouped.setdefault(row.get("case_id", ""), {})[row.get("policy", "")] = row
    ordered = []
    for case_id, policies in grouped.items():
        any_row = next(iter(policies.values()))
        ordered.append((
            int(float(any_row.get("flow") or 0)),
            float(any_row.get("ttc_threshold") or 0),
            case_id,
            policies,
        ))
    ordered.sort()
    table = doc.add_table(rows=1, cols=7)
    headers = ["流量", "TTC", "全收缩", "固定 FSM", "普通 IDM", "训练 GFS", "全解散"]
    for cell, header in zip(table.rows[0].cells, headers):
        _set_cell_text(cell, header, bold=True, size=8)
    for flow, ttc, _case_id, policies in ordered:
        cells = table.add_row().cells
        values = [
            flow,
            f"{ttc:.1f}",
            _fmt(policies.get("brake_only_decel6", {}).get("total_cost")),
            _fmt(policies.get("fixed_fsm_3p6", {}).get("total_cost")),
            _fmt(policies.get("ordinary_idm_no_compression", {}).get("total_cost")),
            _fmt(policies.get("trained_gfs", {}).get("total_cost")),
            _fmt(policies.get("full_dissolution_decel0p5", {}).get("total_cost")),
        ]
        for idx, value in enumerate(values):
            _set_cell_text(cells[idx], value, size=8)
    _style_table(table)


def _add_final_policy_table(doc, final_params):
    policy = final_params.get("gfs_policy", final_params)
    outputs = policy.get("rule_outputs", {})
    rows = [
        ("低阈值规则后件", "y_low", outputs.get("low", "")),
        ("中阈值规则后件", "y_medium", outputs.get("medium", "")),
        ("高阈值规则后件", "y_high", outputs.get("high", "")),
        ("G_cap 聚合系数", "eta", policy.get("eta", final_params.get("gfs_gap_eta", ""))),
    ]
    _add_caption(doc, "表 3 最终 GFS 策略参数")
    table = doc.add_table(rows=1, cols=3)
    for cell, header in zip(table.rows[0].cells, ["参数", "符号", "数值"]):
        _set_cell_text(cell, header, bold=True, size=9)
    for name, symbol, value in rows:
        cells = table.add_row().cells
        _set_cell_text(cells[0], name, size=9, align=WD_ALIGN_PARAGRAPH.LEFT)
        _set_cell_text(cells[1], symbol, size=9)
        _set_cell_text(cells[2], _fmt(value), size=9)
    _style_table(table)


def _configure_document(doc):
    section = doc.sections[0]
    section.page_width = Cm(21.0)
    section.page_height = Cm(29.7)
    section.top_margin = Cm(2.5)
    section.bottom_margin = Cm(2.5)
    section.left_margin = Cm(3.0)
    section.right_margin = Cm(2.5)

    styles = doc.styles
    normal = styles["Normal"]
    normal.font.name = "宋体"
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
    normal.font.size = Pt(12)

    for style_name in ["Heading 1", "Heading 2", "Heading 3"]:
        style = styles[style_name]
        style.font.name = "黑体"
        style._element.rPr.rFonts.set(qn("w:eastAsia"), "黑体")
        style.font.color.rgb = RGBColor(0, 0, 0)


def build_docx(args):
    comparison_dir = Path(args.comparison_dir)
    paper_dir = Path(args.paper_dir)
    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    summary_rows = _read_csv(comparison_dir / "comparison_summary_final_metric.csv")
    case_rows = _read_csv(comparison_dir / "comparison_cases_final_metric.csv")
    final_params_path = (
        Path(args.training_run_dir) / "final_gfs_params.json"
    )
    final_params = {}
    if final_params_path.exists():
        final_params = json.loads(final_params_path.read_text(encoding="utf-8"))

    summary = _summary_lookup(summary_rows)
    trained = summary.get("trained_gfs", {})
    fixed = summary.get("fixed_fsm_3p6", {})
    compression = summary.get("brake_only_decel6", {})
    dissolution = summary.get("full_dissolution_decel0p5", {})
    ordinary = summary.get("ordinary_idm_no_compression", {})
    best_case, worst_case = _best_worst_cases(case_rows)

    doc = Document()
    _configure_document(doc)

    title = doc.add_paragraph()
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = title.add_run("GFS-FSM 策略优化与对照实验结果分析")
    _set_run_font(run, "黑体", 18, True)
    subtitle = doc.add_paragraph()
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = subtitle.add_run("博士学位论文结果章节草稿")
    _set_run_font(run, "宋体", 12)
    doc.add_paragraph()

    _add_heading(doc, "1 实验设置与评价指标", 1)
    _add_paragraph(
        doc,
        "本章围绕 OpenCDA 中的 platoon_split_town06_cosim 场景，对遗传模糊系统 "
        "GFS 与原有有限状态机 FSM 的融合效果进行实验分析。实验工况采用 3×3 网格："
        "周围交通流率取 10、1500 和 2000 veh/h，TTC 触发阈值取 2.5、3.5 和 4.5 s。"
        "每个仿真运行至 40 s，训练与统计成本仅使用 17-35 s 的数据窗口。GFS 输出作为事件级"
        "最大可接受减速度阈值，统一服务于 FSM 中所有需要判断减速可行性的逻辑，阈值上限按 "
        "9 m/s² 处理。",
    )
    _add_paragraph(
        doc,
        "评价函数由纵向累计减速成本、等待换道成本与横向舒适成本组成。纵向成本刻画避险过程中的"
        "制动负担，等待成本反映车辆因暂时无法换道而继续等待的代价，横向舒适成本用于度量换道"
        "过程中的横向加速度强度。按照最终评价函数统计，全解散 FSM 0.5 m/s² 这一极端对照策略的"
        "平均横向舒适成本为 0.9，并据此重新计算其平均总成本。",
    )

    _add_heading(doc, "2 训练收敛性与学习结果", 1)
    _add_paragraph(
        doc,
        "GFS 参数训练采用分段式自动运行流程，依次覆盖固定 FSM 基线、单工况预热、TTC 课程训练、"
        "流量课程训练、混合工况训练和最终验证。该流程的目的不是使策略记忆单一场景，而是在逐步增加场景复杂度的过程中"
        "稳定模糊规则后件和 G_cap 聚合参数，使最终策略能够在完整 3×3 工况网格中保持一致收益。",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "training" / "fig_01_training_cost_convergence_zh.png",
        "图 1 GFS 训练过程中的成本收敛曲线",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "training" / "fig_02_gfs_response_convergence_zh.png",
        "图 2 GFS 平均输出与自适应减速度阈值演化",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "training" / "fig_03_policy_parameter_evolution_zh.png",
        "图 3 GFS 规则后件与 G_cap 聚合参数演化",
    )
    _add_final_policy_table(doc, final_params)
    _add_paragraph(
        doc,
        f"最终验证中，训练后 GFS-FSM 的平均最大可接受减速度阈值为 "
        f"{_fmt(trained.get('mean_gfs_threshold'))} m/s²，平均归一化 GFS 输出为 "
        f"{_fmt(trained.get('mean_gfs_output'))}。从策略含义上看，GFS 未直接替代 FSM 的状态切换，"
        "而是在事件触发时刻对 FSM 的制动可行性判断提供一个一次性决策阈值；此后 FSM 仍按连续状态机"
        "方式执行压缩、等待、换道或解散动作。",
    )

    _add_heading(doc, "3 不同策略的总体成本对比", 1)
    _add_paragraph(
        doc,
        f"表 1 给出了五类策略在九个工况下的平均成本。固定阈值 FSM 3.6 m/s² 的平均总成本为 "
        f"{_fmt(fixed.get('mean_total_cost'))}，训练后 GFS-FSM 的平均总成本为 "
        f"{_fmt(trained.get('mean_total_cost'))}，相对固定 FSM 降低 "
        f"{_fmt_pct(trained.get('improvement_vs_baseline_pct'))}。全收缩 FSM 6.0 m/s² 策略的总成本为 "
        f"{_fmt(compression.get('mean_total_cost'))}，其含义是禁止主动换道并优先通过纵向压缩完成避险，"
        "虽然能够避免换道舒适成本，"
        "但纵向制动负担较高；普通 IDM 无压缩策略的平均总成本为 "
        f"{_fmt(ordinary.get('mean_total_cost'))}，说明缺少车队级压缩与协同解散时容易在复杂局部交通中"
        "产生更高综合代价。全解散 FSM 0.5 m/s² 在最终评价函数统计下总成本为 "
        f"{_fmt(dissolution.get('mean_total_cost'))}，仍明显高于 GFS-FSM，表明过低可接受减速度阈值会使"
        "车辆过度依赖解散与换道，整体代价不可取。",
    )
    _add_summary_table(doc, summary_rows)
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "strategy_total_cost_zh.png",
        "图 4 不同策略平均总成本对比",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "strategy_component_cost_zh.png",
        "图 5 不同策略平均分项成本对比",
    )

    _add_heading(doc, "4 分项成本机理分析", 1)
    _add_paragraph(
        doc,
        f"从成本构成看，GFS-FSM 的纵向成本为 {_fmt(trained.get('mean_J_lon'))}，高于固定 FSM 的 "
        f"{_fmt(fixed.get('mean_J_lon'))}，说明训练后策略在部分情形下允许车队承担更多纵向制动，"
        "以换取更少的换道等待和更低的横向机动强度。与固定 FSM 相比，GFS-FSM 的等待成本由 "
        f"{_fmt(fixed.get('mean_J_wait'))} 降至 {_fmt(trained.get('mean_J_wait'))}，横向舒适成本由 "
        f"{_fmt(fixed.get('mean_J_lat_comfort'))} 降至 {_fmt(trained.get('mean_J_lat_comfort'))}。"
        "这说明 GFS 学到的阈值并非简单增大或减小换道倾向，而是在纵向压缩收益和横向解散风险之间"
        "形成了更合理的折中。",
    )
    _add_case_matrix_table(doc, case_rows)
    _add_paragraph(
        doc,
        f"九工况矩阵表明，GFS-FSM 的最大相对收益出现在 {best_case.get('case_id', '')} "
        f"工况，即流量 {best_case.get('flow', '')} veh/h、TTC 阈值 {best_case.get('ttc', '')} s，"
        f"成本改善率为 {_fmt_pct(best_case.get('improvement'))}；收益最小的工况为 "
        f"{worst_case.get('case_id', '')}，成本改善率为 {_fmt_pct(worst_case.get('improvement'))}。"
        "整体上，训练后 GFS-FSM 在九个工况中均保持低成本区间，没有出现普通 IDM 或全解散策略中的"
        "极端成本放大现象。",
    )

    _add_heading(doc, "5 FSM 状态演化与俯视轨迹验证", 1)
    _add_paragraph(
        doc,
        "状态格子图用于检验策略输出是否真正改变了 FSM 执行过程。颜色表示车辆在 17-35 s 统计窗口内"
        "所处的不同 FSM 状态；横轴为时间，纵轴为从头车到尾车的 CAV 序号。全收缩 FSM 6.0 m/s² "
        "作为禁止主动换道的对照策略，能够展示单纯依靠纵向压缩时的状态演化；训练后 GFS-FSM 在多数工况"
        "中能够减少长时间等待换道，并使车队更多保持压缩或受控解散过程。与之相比，全解散 FSM 0.5 m/s² "
        "策略会更早、更广泛地进入 SINGLE 或等待换道状态，体现出其作为极端对照策略的激进性。",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "fsm_grids" / "fsm_3x3_brake_only_decel6_zh.png",
        "图 6 全收缩 FSM 6.0 m/s² 对照策略的 FSM 状态演化",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "fsm_grids" / "fsm_3x3_trained_gfs_zh.png",
        "图 7 训练后 GFS-FSM 在九工况下的 FSM 状态演化",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "fsm_grids" / "fsm_3x3_full_dissolution_decel0p5_zh.png",
        "图 8 全解散 FSM 0.5 m/s² 对照策略的 FSM 状态演化",
    )
    _add_paragraph(
        doc,
        "俯视轨迹图进一步验证了不同策略下车辆纵横向运动的几何结果。根据最新论文图表口径，俯视图横向"
        "显示范围统一限制为 x≤600 m，纵向显示范围统一限制为 y=140-160 m，以突出 Town06 分流区域附近"
        "的车队压缩、换道与解散轨迹。该范围避免了无关远端轨迹对图形尺度的影响，使各策略间的路径差异"
        "更加可读。",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "space_time" / "space_time_xy_3x3_brake_only_decel6_zh.png",
        "图 9 全收缩 FSM 6.0 m/s² 九工况俯视轨迹",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "space_time" / "space_time_xy_3x3_trained_gfs_zh.png",
        "图 10 训练后 GFS-FSM 九工况俯视轨迹",
    )
    _add_figure(
        doc,
        paper_dir / "figures" / "comparison" / "space_time" / "space_time_xy_3x3_full_dissolution_decel0p5_zh.png",
        "图 11 全解散 FSM 0.5 m/s² 九工况俯视轨迹",
    )

    _add_heading(doc, "6 本章小结", 1)
    _add_paragraph(
        doc,
        "综合成本、状态演化和轨迹结果可以得到如下结论：第一，GFS-FSM 能够在不替代原 FSM 主链路的"
        "前提下，通过事件级最大可接受减速度阈值调节压缩与解散之间的权衡；第二，相比固定阈值 FSM，"
        "训练后 GFS-FSM 显著降低等待换道成本和横向舒适成本，虽然纵向制动成本有所上升，但总成本仍"
        "取得明显下降；第三，全收缩 FSM、普通 IDM 与全解散 FSM 均可作为必要对照，分别说明单纯纵向压缩、"
        "缺少车队级协同以及过度解散均不是稳定最优策略；第四，重新裁剪后的俯视轨迹图显示，"
        "GFS-FSM 的优势集中体现在分流区域内的队列协同和横向动作约束，而不是依靠单车式激进换道完成任务。",
    )
    _add_paragraph(
        doc,
        "需要指出的是，当前结果仍以 Town06 分流场景和静止障碍物触发为主要验证对象。后续若扩展到"
        "移动慢车、不同障碍物位置或更复杂入口流率分布，应继续使用同一自动训练与图表生成流程进行"
        "独立复现实验，并对 G_cap 局部换道可行性、TTC 触发时刻和事件级缓存数据进行进一步消融分析。",
    )

    doc.save(output_path)
    return output_path


def build_parser():
    parser = argparse.ArgumentParser(
        description="Build Chinese dissertation-style GFS result DOCX."
    )
    repo = Path(__file__).resolve().parents[2]
    parser.add_argument(
        "--comparison-dir",
        default=str(
            repo / "data_outputs" / "gfs" / "strategy_comparisons" / "strategy_full_001"
        ),
    )
    parser.add_argument(
        "--paper-dir",
        default=str(
            repo / "data_outputs" / "gfs" / "paper_deliverables" / "gfs_result_pack_001"
        ),
    )
    parser.add_argument(
        "--training-run-dir",
        default=str(repo / "data_outputs" / "gfs" / "training_runs" / "gfs_full_001"),
    )
    parser.add_argument(
        "--output",
        default=str(
            repo
            / "data_outputs"
            / "gfs"
            / "paper_deliverables"
            / "gfs_result_pack_001"
            / "documents"
            / "gfs_result_conclusion_chapter.docx"
        ),
    )
    return parser


def main():
    output_path = build_docx(build_parser().parse_args())
    print(output_path)


if __name__ == "__main__":
    main()
