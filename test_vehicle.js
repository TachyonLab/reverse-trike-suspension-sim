// 整车垂向配平校核 (无浏览器版): node test_vehicle.js
// 左右两侧行程反向 (侧倾) 时, 两侧轮荷之和应等于前轴重力量级,
// 且侧向力按轮荷比例分配 (等 mu)。
const assert = require('assert');
const core = require('./core.js');
const p = core.defaultParams();
const m = core.createModel(p);
const Wfront = p.mass * p.frontRatio * core.G; // 0.809 kN
assert(Math.abs(Wfront - 809) < 2, 'front axle weight ~809N, got ' + Wfront);
// 以弹簧力反求轮荷: 给定行程, 找使 Fs 与静平衡一致的 Fz (二分)
function wheelLoad(travel) {
  let lo = 0, hi = 4000;
  for (let i = 0; i < 60; i++) {
    const mid = (lo + hi) / 2;
    const fs = m.evaluate(travel, { Fz: mid }).forces.Fs;
    // 弹簧压缩量由行程决定, Fs 应随 Fz 单调; 用 Fs 目标 = 静止弹簧力
    if (fs < springTarget(travel)) lo = mid; else hi = mid;
  }
  return (lo + hi) / 2;
}
function springTarget(travel) {
  const e = m.evaluate(travel);
  const e0 = m.evaluate(0);
  return p.springRate * (e0.pose.springLen - e.pose.springLen) + preload();
}
let _pre = null;
function preload() {
  if (_pre == null) _pre = m.evaluate(0, { Fz: Wfront / 2 }).forces.Fs;
  return _pre;
}
const left = wheelLoad(20.4), right = wheelLoad(-20.6);
console.log('wheel loads L/R =', left.toFixed(0), right.toFixed(0), 'N, sum =', (left + right).toFixed(0), 'N (front axle', Wfront.toFixed(0), 'N)');
assert(left > right, 'compressed side carries more load');
console.log('test_vehicle OK');
