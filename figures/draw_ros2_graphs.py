from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Ellipse, FancyArrowPatch, Rectangle
from matplotlib.path import Path as PlotPath

OUT = Path(__file__).resolve().parent
FONT = Path("C:/Windows/Fonts/msyh.ttc")
ZH = FontProperties(fname=str(FONT)) if FONT.exists() else FontProperties(family="Noto Sans CJK SC")
INK = "#131313"
MUTED = "#666666"
plt.rcParams.update({"font.family": "DejaVu Sans", "pdf.fonttype": 3})


def canvas(width, height):
    fig = plt.figure(figsize=(width / 130, height / 130), facecolor="white")
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, width), ylim=(height, 0))
    ax.axis("off")
    return fig, ax


def label(ax, x, y, name, size=9, color=INK, bold=False, align="center", zh=False):
    ax.text(x, y, name, ha=align, va="center", fontsize=size, color=color,
            fontproperties=ZH if zh else None, fontweight="bold" if bold else "normal", zorder=5)


def node(ax, x, y, width, name):
    ax.add_patch(Ellipse((x, y), width, 52, facecolor="white", edgecolor=INK, lw=1.3, zorder=3))
    label(ax, x, y, name, 7.8, bold=True)


def box(ax, x, y, width, text, muted=False):
    color = MUTED if muted else INK
    ax.add_patch(Rectangle((x-width/2, y-16), width, 32, facecolor="white",
                           edgecolor=color, lw=.9, zorder=3))
    label(ax, x, y, text, 6.95, color)


def lane(ax, x, y, width, height, name):
    ax.add_patch(Rectangle((x, y), width, height, facecolor="#f7f7f7",
                           edgecolor="#c5c5c5", lw=.8, zorder=0))
    label(ax, x+12, y+16, name, 8.3, MUTED, bold=True, align="left")


def arrow(ax, points, muted=False, curve=0):
    color = MUTED if muted else INK
    options = {"arrowstyle": "-|>", "mutation_scale": 10, "lw": 1,
               "color": color, "linestyle": (0, (4, 3)) if muted else "-", "zorder": 2,
               "shrinkA": 0, "shrinkB": 0}
    if len(points) == 2:
        patch = FancyArrowPatch(*points, connectionstyle=f"arc3,rad={curve}", **options)
    else:
        patch = FancyArrowPatch(path=PlotPath(points), **options)
    ax.add_patch(patch)


def header(ax, title, subtitle, width):
    label(ax, 36, 34, title, 16, align="left", zh=True)
    label(ax, 36, 66, subtitle, 9.5, MUTED, align="left", zh=True)
    ax.plot([36, width-36], [88, 88], color="#cccccc", lw=.8)


def save(fig, name):
    fig.savefig(OUT / f"{name}.png", dpi=240, facecolor="white")
    fig.savefig(OUT / f"{name}.pdf", facecolor="white")
    plt.close(fig)


def overview():
    fig, ax = canvas(1470, 460)
    header(ax, "VINS-Mono 节点通信总览", "ROS 2 Jazzy  ·  TUM VI Corridor 4  ·  单目相机与 IMU", 1470)
    node(ax, 142, 248, 228, "/rosbag2_player")
    node(ax, 489, 310, 258, "/feature_tracker/feature_tracker")
    node(ax, 885, 248, 258, "/vins_estimator/vins_estimator")
    node(ax, 1267, 169, 234, "/pose_graph/pose_graph")
    node(ax, 1291, 337, 176, "RViz2")
    arrow(ax, [(247,258),(362,301)])
    label(ax, 320, 257, "/cam0/image_raw")
    arrow(ax, [(256,240),(757,240)])
    label(ax, 507, 220, "/imu0")
    arrow(ax, [(618,306),(777,262)])
    label(ax, 724, 313, "/feature_tracker/feature", 7.4)
    label(ax, 724, 333, "/feature_tracker/restart", 7.4)
    arrow(ax, [(203,226),(341,139),(1170,153)], True)
    label(ax, 555, 122, "/cam0/image_raw", 8.6, MUTED)
    arrow(ax, [(1000,237),(1169,183)])
    label(ax, 1110, 245, "/vins_estimator/odometry", 7.6)
    arrow(ax, [(1185,154),(1103,119),(947,225)], True)
    label(ax, 1098, 102, "/pose_graph/match_points", 8.2, MUTED)
    arrow(ax, [(951,270),(1215,325)])
    label(ax, 1078, 274, "/vins_estimator/path", 8.6)
    arrow(ax, [(595,325),(687,376),(1146,376),(1223,352)])
    label(ax, 890, 396, "/feature_tracker/feature_img", 8.8)
    arrow(ax, [(1271,195),(1283,311)])
    label(ax, 1374, 253, "/pose_graph/\ncamera_pose_visual", 7.4)
    arrow(ax, [(39,432),(82,432)], True)
    label(ax, 95, 432, "虚线表示回环相关接口，当前 TUM 配置关闭回环。RViz2 随启动选项启用。", 8.6, MUTED, align="left", zh=True)
    save(fig, "ros2_node_overview")


def detail():
    fig, ax = canvas(2040, 935)
    header(ax, "VINS-Mono 发布与订阅关系", "ROS 2 Jazzy  ·  TUM VI Corridor 4  ·  椭圆表示节点，矩形表示话题", 2040)
    node(ax, 125, 410, 218, "/rosbag2_player")
    node(ax, 526, 350, 275, "/feature_tracker/feature_tracker")
    node(ax, 1020, 410, 270, "/vins_estimator/vins_estimator")
    node(ax, 1582, 412, 230, "/pose_graph/pose_graph")
    box(ax, 303, 350, 154, "/cam0/image_raw")
    box(ax, 303, 468, 154, "/imu0")
    arrow(ax, [(224,400),(226,350)])
    arrow(ax, [(224,420),(226,468)])
    arrow(ax, [(380,350),(388,350)])
    arrow(ax, [(380,468),(501,468),(858,468),(909,424)])
    lane(ax, 675, 241, 207, 165, "feature_tracker")
    tracker = [(289,"feature_img"),(337,"feature"),(385,"restart")]
    for y, name in tracker:
        box(ax, 778, y, 186, f"/feature_tracker/{name}")
        arrow(ax, [(653,350),(685,y)], curve=-.06)
        if name != "feature_img":
            arrow(ax, [(871,y),(896,y),(931,391)] if name=="feature" else [(871,y),(902,385),(933,398)])
    lane(ax, 1180, 153, 274, 445, "vins_estimator")
    cross = [(199,"keyframe_pose",True),(253,"keyframe_point",True),
             (307,"extrinsic",False),(361,"odometry",False),(415,"imu_propagate",True),
             (469,"relo_relative_pose",True)]
    for y, name, muted in cross:
        box(ax, 1317, y, 252, f"/vins_estimator/{name}", name == "relo_relative_pose")
        arrow(ax, [(1150,410),(1191,y)], name == "relo_relative_pose")
        arrow(ax, [(1443,y),(1484,y),(1490,406+(y-361)*.045)], muted)
    box(ax, 1317, 541, 252, "/tf")
    arrow(ax, [(1114,428),(1191,541)])
    lane(ax, 1175, 624, 512, 250, "vins_estimator")
    outputs = ["path","relocalization_path","point_cloud","history_cloud",
               "key_poses","camera_pose","camera_pose_visual"]
    for i, name in enumerate(outputs):
        x = 1305 if i < 4 else 1556
        y = 679+48*(i if i < 4 else i-4)
        box(ax, x, y, 235, f"/vins_estimator/{name}")
    arrow(ax, [(1060,435),(1060,650),(1175,650)])
    lane(ax, 1716, 112, 292, 547, "pose_graph")
    graph = [(166,"match_points",True),(224,"base_path",True),(282,"match_image",True),
             (340,"no_loop_path",False),(398,"pose_graph_path",True),(456,"pose_graph",True),
             (514,"path_1 ... path_9",True),(572,"key_odometrys",False),(630,"camera_pose_visual",False)]
    for y, name, muted in graph:
        box(ax, 1862, y, 270, f"/pose_graph/{name}", muted)
        arrow(ax, [(1683,411),(1710,y),(1727,y)], muted)
    arrow(ax, [(1727,166),(1683,166),(1598,111),(1035,111),(1035,384)], True)
    arrow(ax, [(365,366),(399,398),(399,895),(1700,895),(1700,612),(1582,612),(1582,438)], True)
    label(ax, 38, 920, "虚线表示当前配置不使用的处理分支或输出；话题接口按源码声明绘制。附加估计器输出集中列于下方。", 8.6, MUTED, align="left", zh=True)
    save(fig, "ros2_topic_graph")


if __name__ == "__main__":
    overview()
    detail()

