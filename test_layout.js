// 地面参考系接地点校核: node test_layout.js
// core 单侧模型以车身为参考: 接地点相对静止地面线偏移 = 行程,
// 整车层 (app.js) 再把地面固定、车身升沉/侧倾, 使 CP 落回 y=0。
const assert = require('assert');
const core = require('./core.js');
const p = core.defaultParams();
const m = core.createModel(p);
for (let t = -80; t <= 80; t += 5) {
  const e = m.evaluate(t);
  assert(Math.abs(e.pose.CP.y - t) < 1.5, 'CP.y offset at travel ' + t + ': ' + e.pose.CP.y);
  assert(Math.abs(e.pose.W.y - (p.R + t)) < 1.5, 'W.y at travel ' + t);
  assert(e.pose.CP.x > 0, 'CP outboard');
}
console.log('test_layout OK  CP offset = travel, W.y = R + travel (-80..80mm)');
