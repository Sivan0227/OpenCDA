# -*- coding: utf-8 -*-
"""Plot CARLA torque and derived power curves for two vehicle blueprints."""

import math
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager


OUTPUT_PATH = Path("data_outputs/carla_vehicle_power_curves_model3_mkz2020.png")
MICROSOFT_YAHEI = Path("C:/Windows/Fonts/msyh.ttc")

VEHICLES = [
    {
        "name": "Tesla Model 3",
        "blueprint": "vehicle.tesla.model3",
        "torque_curve": [
            (0.0, 400.0),
            (1890.7607421875, 500.0),
            (4800.46533203125, 499.6101989746094),
        ],
    },
    {
        "name": "Lincoln MKZ 2020",
        "blueprint": "vehicle.lincoln.mkz_2020",
        "torque_curve": [
            (302.80419921875, 307.14996337890625),
            (2750.0, 543.0),
            (6500.0, 440.0),
        ],
    },
]


def configure_chinese_font():
    """Use Microsoft YaHei when available, with a basic fallback."""
    if MICROSOFT_YAHEI.exists():
        font_manager.fontManager.addfont(str(MICROSOFT_YAHEI))
        font_name = font_manager.FontProperties(
            fname=str(MICROSOFT_YAHEI)).get_name()
        plt.rcParams["font.family"] = font_name
    else:
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]

    plt.rcParams["axes.unicode_minus"] = False


def calculate_power_kw(rpm, torque_nm):
    return torque_nm * rpm * 2.0 * math.pi / 60.0 / 1000.0


def annotate_points(axis, xs, ys, unit, offset=(0, 8), va="bottom"):
    for x_value, y_value in zip(xs, ys):
        axis.annotate(
            f"{y_value:.1f}{unit}",
            xy=(x_value, y_value),
            xytext=offset,
            textcoords="offset points",
            ha="center",
            va=va,
            fontsize=9,
        )


def annotate_power_points(axis, xs, ys):
    for x_value, y_value in zip(xs, ys):
        if abs(y_value) < 1e-6:
            offset = (0, 8)
            va = "bottom"
        else:
            offset = (0, -14)
            va = "top"

        axis.annotate(
            f"{y_value:.1f}kW",
            xy=(x_value, y_value),
            xytext=offset,
            textcoords="offset points",
            ha="center",
            va=va,
            fontsize=9,
        )


def plot_vehicle(axis, vehicle):
    rpm_values = [point[0] for point in vehicle["torque_curve"]]
    torque_values = [point[1] for point in vehicle["torque_curve"]]
    power_values = [
        calculate_power_kw(rpm, torque)
        for rpm, torque in vehicle["torque_curve"]
    ]

    torque_line, = axis.plot(
        rpm_values,
        torque_values,
        color="#1f77b4",
        marker="o",
        linewidth=2.4,
        markersize=6,
        label="扭矩",
    )
    axis.set_title(
        f"{vehicle['name']} 动力曲线\n{vehicle['blueprint']}",
        fontsize=14,
        pad=12,
    )
    axis.set_xlabel("发动机转速 (rpm)", fontsize=12)
    axis.set_ylabel("扭矩 (N·m)", fontsize=12, color="#1f77b4")
    axis.tick_params(axis="y", labelcolor="#1f77b4")
    axis.grid(True, linestyle="--", linewidth=0.6, alpha=0.35)
    axis.set_xlim(0, max(rpm_values) * 1.05)
    axis.set_ylim(0, max(torque_values) * 1.20)
    annotate_points(axis, rpm_values, torque_values, "N·m")

    power_axis = axis.twinx()
    power_line, = power_axis.plot(
        rpm_values,
        power_values,
        color="#d62728",
        marker="s",
        linestyle="--",
        linewidth=2.2,
        markersize=5,
        label="功率",
    )
    power_axis.set_ylabel("功率 (kW)", fontsize=12, color="#d62728")
    power_axis.tick_params(axis="y", labelcolor="#d62728")
    power_axis.set_ylim(0, max(power_values) * 1.20)
    annotate_power_points(power_axis, rpm_values, power_values)

    lines = [torque_line, power_line]
    axis.legend(
        lines,
        [line.get_label() for line in lines],
        loc="upper left",
        frameon=True,
        framealpha=0.9,
    )


def main():
    configure_chinese_font()
    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)

    figure, axes = plt.subplots(1, 2, figsize=(14, 5.8), constrained_layout=True)
    figure.suptitle(
        "CARLA 蓝图车辆动力曲线对比",
        fontsize=18,
        y=1.04,
    )

    for axis, vehicle in zip(axes, VEHICLES):
        plot_vehicle(axis, vehicle)

    figure.savefig(OUTPUT_PATH, dpi=300, bbox_inches="tight")
    print(OUTPUT_PATH.resolve())


if __name__ == "__main__":
    main()
