#!/usr/bin/env python3
"""Write the Lichtblick layouts for the real Jackal and the sim from one definition. Edit here, rerun.

    python3 tools/make_layout.py      # writes config/lichtblick-real.json and config/lichtblick-sim.json

Both files hold the same tabs and panels; only the robot namespace differs: the real J100 is
/j100_0924, the sim is /j100_0924_sim (config/robot.example.yaml). A panel whose topic one robot
does not publish (sim: RealSense, Hesai, controller; real: gimbal cameras, truth, system graph)
just waits for data, so a sensor added later shows up without a layout change.
Lichtblick 1.30 notes: a Map panel id gave "Unknown panel type" (GPS is shown as the raw fix), a
user script broke the web build's data source (button names are Plot labels instead), and STL
meshes need `meshUpAxis: z_up` or the Jackal renders exploded.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REAL_NS = "j100_0924"         # the lab's J100 (serial cpr-j100-0924)
SIM_NS = REAL_NS + "_sim"     # must match system.ros2.namespace in config/robot.example.yaml
OUTPUTS = {"real": (REAL_NS, ROOT / "config/lichtblick-real.json"),
           "sim": (SIM_NS, ROOT / "config/lichtblick-sim.json")}

XYZ = ["#e5484d", "#30a46c", "#0091ff"]
PALETTE = XYZ + ["#f5a524", "#8e4ec6", "#12a594"]
WHEEL, EKF, TRUTH = "#f5a524", "#0091ff", "#a1a1aa"  # same source, same colour in every plot

# Button names in joy_node order for the ds4drv xpad layout.
BUTTONS = ["Cross", "Circle", "Square", "Triangle", "L1 (enable)", "R1 (turbo)", "Share",
           "Options", "PS", "L3", "R3", "D-pad left", "D-pad right", "D-pad up", "D-pad down"]

# tools/pose_error.py FIELDS indices in <ns>/greenhouse/eval/{ekf,wheel_odom}_error.data.
ERROR = {"x": 0, "y": 1, "planar": 2, "yaw": 3, "vx": 4, "wz": 5}
ESTIMATE = {"x": 6, "y": 7, "yaw": 8, "vx": 9, "wz": 10}
TRUTH_OFFSET = 5  # truth_* = estimate_* + 5

# Frames with axes drawn in the 3D panel; every other known frame is listed hidden.
SHOWN_FRAMES = ("base_link", "lidar2d_0_laser", "lidar3d_0_laser_link", "camera_0_link", "imu_0_link",
                "fpb30_carriage", "camera1_link", "camera2_link")
HIDDEN_FRAMES = ("odom", "map", "greenhouse", "chassis_link", "default_mount", "front_0_mount",
                 "rear_0_mount", "front_fender_link", "rear_fender_link", "gps_0_link",
                 "lidar2d_0_link", "lidar3d_0_base_link", "camera1_optical", "camera2_optical",
                 "fpb30_motor", "fpb30_mount", "fpb30_mount_upright", "fpb30_rail", "fpb30_top_cap",
                 "gimbal_crossbar", "gimbal1_base", "gimbal1_roll_link", "gimbal1_yaw_link",
                 "gimbal2_base", "gimbal2_roll_link", "gimbal2_yaw_link",
                 *(f"{c}_{s}_wheel_link" for c in ("front", "rear") for s in ("left", "right")))


def row(a, b, pct=50.0):
    return {"direction": "row", "first": a, "second": b, "splitPercentage": pct}


def col(a, b, pct=50.0):
    return {"direction": "column", "first": a, "second": b, "splitPercentage": pct}


def layout(namespace: str) -> dict:
    ns = "/" + namespace
    gh = ns + "/greenhouse"

    def plot(title, unit, paths):
        """paths: (topic path under the namespace, label[, colour])."""
        return {
            "lichtblickPanelTitle": title, "yAxisLabel": unit,
            "paths": [{"value": ns + p[0], "enabled": True, "timestampMethod": "receiveTime",
                       "label": p[1], "color": p[2] if len(p) > 2 else PALETTE[i % len(PALETTE)]}
                      for i, p in enumerate(paths)],
            "showXAxisLabels": True, "showYAxisLabels": True, "showLegend": True,
            "legendDisplay": "floating", "showPlotValuesInLegend": True, "isSynced": True,
            "xAxisVal": "timestamp", "followingViewWidth": 60, "sidebarDimension": 240,
        }

    def image(title, topic, **mode):
        return {"lichtblickPanelTitle": title, "imageMode": {"imageTopic": ns + topic, **mode}}

    def vs_truth(title, unit, key):
        e, t = ESTIMATE[key], ESTIMATE[key] + TRUTH_OFFSET
        return plot(title, unit, [(f"/greenhouse/eval/wheel_odom_error.data[{e}]", "wheel odom", WHEEL),
                                  (f"/greenhouse/eval/ekf_error.data[{e}]", "EKF", EKF),
                                  (f"/greenhouse/eval/ekf_error.data[{t}]", "truth", TRUTH)])

    def error(title, unit, key):
        i = ERROR[key]
        return plot(title, unit, [(f"/greenhouse/eval/wheel_odom_error.data[{i}]", "wheel odom - truth", WHEEL),
                                  (f"/greenhouse/eval/ekf_error.data[{i}]", "EKF - truth", EKF)])

    three_d = {
        "lichtblickPanelTitle": "Robot, TF, lidar",
        "followTf": "base_link", "followMode": "follow-position",
        "scene": {"transforms": {"showLabel": False, "axisScale": 0.5}, "meshUpAxis": "z_up"},
        "cameraState": {"distance": 5, "perspective": True, "phi": 55, "thetaOffset": 140,
                        "targetOffset": [0, 0, 0.4], "target": [0, 0, 0],
                        "targetOrientation": [0, 0, 0, 1], "fovy": 45, "near": 0.01, "far": 5000},
        "topics": {
            ns + "/tf": {"visible": True},
            ns + "/tf_static": {"visible": True},
            ns + "/sensors/lidar2d_0/scan": {"visible": True, "pointSize": 3, "colorMode": "colormap",
                                             "colorField": "range"},
            ns + "/sensors/lidar3d_0/points": {"visible": True, "pointSize": 2, "colorMode": "colormap",
                                               "colorField": "z", "colorMap": "turbo"},
            # Off by default: the RealSense cloud is heavy over wifi. Tick it in the panel settings.
            ns + "/sensors/camera_0/points": {"visible": False, "pointSize": 2, "colorMode": "rgb",
                                              "colorField": "rgb"},
        },
        "layers": {
            "grid": {"layerId": "foxglove.Grid", "visible": True, "label": "Grid", "frameId": "odom",
                     "size": 30, "divisions": 30, "lineWidth": 1, "color": "#248eff40", "order": 1},
            "robot": {"layerId": "foxglove.Urdf", "visible": True, "label": "Robot model", "order": 2,
                      "sourceType": "topic", "topic": ns + "/robot_description", "url": "",
                      "filePath": "", "parameter": "", "framePrefix": "", "displayMode": "auto",
                      "fallbackColor": "#ffffff"},
        },
        "transforms": {f"frame:{f}": {"visible": f in SHOWN_FRAMES}
                       for f in (*SHOWN_FRAMES, *HIDDEN_FRAMES, f"{namespace}/nav_odom", f"{namespace}/nav_base")},
        "publish": {"type": "point"}, "imageMode": {},
    }

    panels = {
        "3D!robot": three_d,
        "Image!cam1": image("Gimbal camera 1 (left)", "/greenhouse/camera1/image"),
        "Image!cam1mono": image("Gimbal camera 1 mono", "/greenhouse/camera1/image_mono"),
        "Image!cam2": image("Gimbal camera 2 (right)", "/greenhouse/camera2/image"),
        "Image!cam2mono": image("Gimbal camera 2 mono", "/greenhouse/camera2/image_mono"),
        "Image!rgb": image("RealSense colour (compressed)", "/sensors/camera_0/color/compressed"),
        # 16-bit depth in mm: 0-4000 spreads the colour map over 0-4 m.
        "Image!depth": image("RealSense depth", "/sensors/camera_0/depth/image",
                             colorMode="colormap", colorMap="turbo", minValue=0, maxValue=4000),
        "Plot!acc": plot("IMU linear acceleration", "m/s²", [
            (f"/sensors/imu_0/data.linear_acceleration.{a}", a, c) for a, c in zip("xyz", XYZ)]),
        "Plot!gyro": plot("IMU angular velocity", "rad/s", [
            (f"/sensors/imu_0/data.angular_velocity.{a}", a, c) for a, c in zip("xyz", XYZ)]),
        "Plot!vel": plot("Velocity: wheel odom vs EKF", "m/s, rad/s", [
            ("/platform/odom.twist.twist.linear.x", "wheel vx", WHEEL),
            ("/platform/odom/filtered.twist.twist.linear.x", "EKF vx", EKF),
            ("/platform/odom.twist.twist.angular.z", "wheel wz", "#f76b15"),
            ("/platform/odom/filtered.twist.twist.angular.z", "EKF wz", "#8e4ec6")]),
        "Plot!pos": plot("EKF position (odom frame)", "m", [
            ("/platform/odom/filtered.pose.pose.position.x", "x", XYZ[0]),
            ("/platform/odom/filtered.pose.pose.position.y", "y", XYZ[1])]),
        "Plot!x": vs_truth("x (greenhouse frame)", "m", "x"),
        "Plot!y": vs_truth("y (greenhouse frame)", "m", "y"),
        "Plot!yaw": vs_truth("yaw", "rad", "yaw"),
        "Plot!vx": vs_truth("vx (body)", "m/s", "vx"),
        "Plot!wz": vs_truth("wz (body)", "rad/s", "wz"),
        "Plot!eplanar": error("Planar position error", "m", "planar"),
        "Plot!ex": error("x error", "m", "x"),
        "Plot!ey": error("y error", "m", "y"),
        "Plot!eyaw": error("Yaw error", "rad", "yaw"),
        "Plot!evx": error("vx error", "m/s", "vx"),
        "Plot!ewz": error("wz error", "rad/s", "wz"),
        "Plot!buttons": plot("Buttons (1 = pressed)", "", [
            (f"/joy_teleop/joy.buttons[{i}]", f"{i} {n}") for i, n in enumerate(BUTTONS)]),
        "Plot!sticks": plot("Sticks (axes 0, 1, 3, 4)", "-1..1", [
            ("/joy_teleop/joy.axes[0]", "0 left X"), ("/joy_teleop/joy.axes[1]", "1 left Y"),
            ("/joy_teleop/joy.axes[3]", "3 right X"), ("/joy_teleop/joy.axes[4]", "4 right Y")]),
        "Plot!triggers": plot("Triggers L2 / R2 (axes 2, 5)", "", [
            ("/joy_teleop/joy.axes[2]", "2 L2"), ("/joy_teleop/joy.axes[5]", "5 R2")]),
        "Plot!cmd": plot("Drive command sent (after twist_mux)", "m/s, rad/s", [
            ("/platform/cmd_vel.twist.linear.x", "linear x"),
            ("/platform/cmd_vel.twist.angular.z", "angular z")]),
        "RawMessages!gps": {"lichtblickPanelTitle": "GPS fix", "topicPath": ns + "/sensors/gps_0/fix",
                            "diffEnabled": False, "diffMethod": "custom", "diffTopicPath": "",
                            "showFullMessageForDiff": False, "expansion": "all"},
        "Plot!battery": plot("Battery voltage", "V", [("/platform/bms/state.voltage", "voltage")]),
        "Plot!charge": plot("Battery charge", "0..1", [("/platform/bms/state.percentage", "charge")]),
        "DiagnosticSummary!diag": {"lichtblickPanelTitle": "Diagnostics", "pinnedIds": [],
                                   "topicToRender": ns + "/diagnostics_agg",
                                   "hardwareIdFilter": "", "sortByLevel": True},
        # viz/subsystem-graph extension; it finds <ns>/greenhouse/viz/graph itself.
        "Greenhouse.Subsystem graph!graph": {"subsystem": "drive"},
    }

    # A panel id sits in one place only, so the first tab gets its own copies of two image panels.
    panels["Image!cam1_main"], panels["Image!rgb_main"] = dict(panels["Image!cam1"]), dict(panels["Image!rgb"])
    tabs = [
        ("Robot and sensors", row("3D!robot", col("Image!cam1_main", "Image!rgb_main"), 60)),
        ("Cameras", row(col("Image!cam1", "Image!cam1mono"),
                        row(col("Image!cam2", "Image!cam2mono"), col("Image!rgb", "Image!depth")), 33.3)),
        ("IMU and odometry", row(col("Plot!acc", "Plot!gyro"), col("Plot!vel", "Plot!pos"))),
        ("Odometry vs truth (sim)", row(col("Plot!x", col("Plot!y", "Plot!yaw"), 33.3),
                                        col("Plot!vx", "Plot!wz"))),
        ("Odometry error (sim)", row(col("Plot!eplanar", col("Plot!ex", "Plot!ey"), 33.3),
                                     col("Plot!eyaw", col("Plot!evx", "Plot!ewz"), 33.3))),
        ("Controller", row("Plot!buttons", col("Plot!sticks", col("Plot!triggers", "Plot!cmd")), 35)),
        ("System graph (sim)", "Greenhouse.Subsystem graph!graph"),
        ("GPS, battery, health", row("RawMessages!gps",
                                     col(col("Plot!battery", "Plot!charge"), "DiagnosticSummary!diag", 40), 35)),
    ]
    # Keep recording in hidden tabs on Lichtblick builds that support keepTabsMounted.
    panels["Tab!hub"] = {"activeTabIdx": 0, "keepTabsMounted": True, "tabs": [{"title": t, "layout": l} for t, l in tabs]}
    return {"configById": panels, "globalVariables": {}, "userNodes": {},
            "playbackConfig": {"speed": 1}, "layout": "Tab!hub"}


def render(namespace: str) -> str:
    return json.dumps(layout(namespace), indent=1, ensure_ascii=False) + "\n"


def main():
    for namespace, path in OUTPUTS.values():
        path.write_text(render(namespace), encoding="utf-8")
        print(f"wrote {path.relative_to(ROOT)} ({namespace})")


if __name__ == "__main__":
    main()
