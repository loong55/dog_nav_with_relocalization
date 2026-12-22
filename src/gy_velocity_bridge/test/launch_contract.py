"""Static ROS launch contract check. Does not start nodes or import ROS."""
from pathlib import Path
import re
from xml.etree import ElementTree as ET

root = Path(__file__).resolve().parents[1]
tree = ET.parse(root / "launch/bridge.launch.xml")
node = tree.find("node")
assert node is not None and node.get("exec") == "velocity_bridge"
args = {a.attrib["name"]: a.attrib["default"] for a in tree.findall("arg")}
types = {"bool": "bool", "double": "float", "int64_t": "int", "std::string": "str"}
cpp = (root / "src/node.cpp").read_text(encoding="utf8")
params = {k: types[t] for t, k in re.findall(
    r'declare_parameter<([\w:]+)>\(\s*"([^"]+)"', cpp)}
assert args.keys() == params.keys(), args.keys() ^ params.keys()
assert len(args) == len(tree.findall("arg")) == len(node.findall("param"))
for item in node.findall("param"):
    k = item.attrib["name"]
    assert item.attrib["type"] == params.pop(k), k
    assert item.attrib["value"] == "$(var " + k + ")", k
assert not params
assert args["mode"] == "dry_run"
assert args["yaw_mode"] == "off"
assert args["max_forward"] == "1.5" and args["max_reverse"] == "0.5"
assert args["retry_stop"] == args["stop_on_feedback_loss"] == "true"
assert args["input_axes"] == "ros" and float(args["spin_xy_epsilon"]) == .01
assert float(args["min_forward_abs"]) == 0 and float(args["max_lateral"]) == .4
assert float(args["gross_factor"]) == 2
assert not {"stop_on_reverse", "enable_accel_limit", "check_range", "check_timeout"} & args.keys()
assert 0 < int(args["period_ms"]) < int(args["timeout_ms"])
# Upstream /gydog/cmd_vel was measured at ~5.5 Hz with gaps up to ~370 ms.
assert int(args["timeout_ms"]) == 450
assert 0 < float(args["yaw_max_rate"]) <= float(args["max_wz"]) == .85
print(f"PASS {len(args)} XML parameters, bindings and safety defaults")

assert args["input_topic"] == "/gydog/cmd_vel"
assert '"input_topic", "/gydog/cmd_vel", fixed' in cpp
print("PASS default input /gydog/cmd_vel in XML and C++")
