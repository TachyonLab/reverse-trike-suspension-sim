// 单侧运动学与力平衡校核: node test_core.js
const assert = require('assert');
const core = require('./core.js');
const p = core.defaultParams();
const m = core.createModel(p);
assert(m.ok, 'default model should be solvable');
// 静止位形: 接地点在地面, 轮心高 = 轮胎半径
const e0 = m.evaluate(0);
assert(Math.abs(e0.pose.CP.y) < 1, 'CP on ground, got ' + e0.pose.CP.y);
assert(Math.abs(e0.pose.W.y - p.R) < 1, 'wheel center height = R');
// 前轴重力一半作用于单侧: 弹簧力为正, 力平衡残差小
const Fz = p.mass * p.frontRatio * core.G / 2;
const e = m.evaluate(0, { Fz, Fy: -Fz * p.ay });
assert(e.forces.Fs > 0, 'spring force positive');
const res = e.forces.residual || e.forces.check;
if (res) for (const k in res) assert(Math.abs(res[k]) < 1, 'residual ' + k);
// 行程扫描有限且单调
let prev = -Infinity;
for (let t = -60; t <= 60; t += 10) {
  const ev = m.evaluate(t, { Fz });
  assert(isFinite(ev.pose.C.x) && isFinite(ev.forces.Fs), 'finite at travel ' + t);
  assert(ev.pose.W.y > prev, 'wheel rises with travel');
  prev = ev.pose.W.y;
}
console.log('test_core OK  Fz=' + Fz.toFixed(1) + 'N Fs=' + e.forces.Fs.toFixed(1) + 'N');
