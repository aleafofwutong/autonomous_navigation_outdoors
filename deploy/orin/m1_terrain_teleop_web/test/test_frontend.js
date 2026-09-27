const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const MonitorModel = require("../static/app.js");

assert.equal(MonitorModel.number(0.125, 2, " m/s"), "0.13 m/s");
assert.equal(MonitorModel.number(null), "--");
assert.equal(MonitorModel.degrees(Math.PI / 2), "90.0°");
assert.equal(MonitorModel.percent(34.56), "34.6%");
assert.equal(MonitorModel.percent(140), "100.0%");
assert.equal(MonitorModel.estopLatched({
  safety: {emergency_stop_requested: true},
  strategy: {state: {software_estop_ok: true}}
}), true);
assert.equal(MonitorModel.estopLatched({
  safety: {emergency_stop_requested: false},
  strategy: {state: {software_estop_ok: false}}
}), true);
assert.equal(MonitorModel.estopLatched({
  safety: {emergency_stop_requested: false},
  strategy: {state: {software_estop_ok: true}}
}), false);
assert.equal(MonitorModel.navigationRunning({
  navigation_control: {requested: true, state: "RUNNING"}
}), true);
assert.equal(MonitorModel.navigationRunning({
  navigation_control: {requested: true, state: "STARTING_ARM"}
}), false);
assert.equal(MonitorModel.navigationMode({
  navigation_control: {mode: "point_to_point"}
}), "point_to_point");
assert.equal(MonitorModel.navigationMode({}), "manual_mapping");

const html = fs.readFileSync(path.join(__dirname, "../static/index.html"), "utf8");
const javascript = fs.readFileSync(path.join(__dirname, "../static/app.js"), "utf8");
assert.match(html, /id="btn-estop"/);
assert.match(html, /id="btn-navigation-start"/);
assert.match(html, /id="btn-p2p-start"/);
assert.match(html, /id="btn-navigation-stop"/);
assert.match(html, /id="target-simulation"/);
assert.match(html, /id="target-robot"/);
assert.match(html, /id="btn-cloud"/);
assert.match(html, /id="btn-terrain-map"/);
assert.match(html, /id="terrain-viewport"/);
assert.match(html, /id="camera-frame"/);
assert.match(javascript, /api\/pointcloud/);
assert.match(javascript, /api\/elevation-map/);
assert.match(javascript, /api\/camera-frame/);
for (const forbidden of ["↑ 前进", "↓ 后退", "启用键盘控制", "恢复急停", "btn-arm", "data-key="]) {
  assert.equal(html.includes(forbidden), false);
}
for (const forbidden of ["keydown", "keyup", "teleop_arm", "key_state", "set_scale"]) {
  assert.equal(javascript.includes(forbidden), false);
}
assert.equal(javascript.includes("set_navigation"), true);
assert.equal(javascript.includes("point_to_point"), true);

console.log("PASS: monitor formatting, guarded navigation, estop latch");
