/* Wishbone Analyzer — 整车前视 / 地面固定参考系 / 左右联动 */
(function () {
  'use strict';

  var Core = window.WBCore;
  var MONO = '"SF Mono", ui-monospace, Menlo, Consolas, monospace';
  var DEG = Math.PI / 180;
  /* 平衡判据（数值容差，不是要求严格为 0） */
  var BAL_TOL_F = 1.0;    // N
  var BAL_TOL_M = 1.0;    // N·m
  var BEAM_TOL_M = 5.0;   // N·m，主动平衡梁调平目标

  function $(id) { return document.getElementById(id); }
  function unit(v) { var l = Math.hypot(v.x, v.y) || 1; return { x: v.x / l, y: v.y / l }; }
  function wheelFy() { return -state.Fz * (state.params.ay || 0); }
  function clamp(v, a, b) { return Math.min(b, Math.max(a, v)); }
  function getPath(o, k) { return k.split('.').reduce(function (a, b) { return a[b]; }, o); }
  function setPath(o, k, v) {
    var ps = k.split('.'), t = o;
    for (var i = 0; i < ps.length - 1; i++) t = t[ps[i]];
    t[ps[ps.length - 1]] = v;
  }
  function signed(v, d) { return (v > 0 ? '+' : '') + v.toFixed(d); }
  function mul(a, s) { return { x: a.x * s, y: a.y * s }; }
  function sub(a, b) { return { x: a.x - b.x, y: a.y - b.y }; }
  function add(a, b) { return { x: a.x + b.x, y: a.y + b.y }; }
  function cross(a, b) { return a.x * b.y - a.y * b.x; }
  function wrapPi(a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

  var COL = {
    gridMinor: 'rgba(70,110,170,0.09)',
    gridMajor: 'rgba(70,110,170,0.17)',
    ground: '#3a5478',
    text: '#dbe7f5',
    muted: '#7d90ab',
    link: '#63b0ff',
    upright: '#a9bed6',
    jointFill: '#0b1525',
    tireFill: '#16233a',
    tireStroke: '#527091',
    rimFill: '#1a2740',
    rimStroke: '#6b86ab',
    spring: '#3ddc97',
    forceZ: '#ff9f43',
    forceY: '#ffb066',
    forceUpper: '#ffd166',
    forceLower: '#4dd0e1',
    forceRA: '#ff7bd5',
    ic: 'rgba(157,123,255,0.5)'
  };

  var STORAGE_KEY = 'wishbone.params.v3';

  function loadStoredParams() {
    var base = Core.defaultParams();
    try {
      var raw = localStorage.getItem(STORAGE_KEY);
      if (!raw) return base;
      var saved = JSON.parse(raw);
      if (!saved || typeof saved !== 'object') return base;
      Object.keys(saved).forEach(function (k) {
        var v = saved[k];
        if (v && typeof v === 'object' && !Array.isArray(v)) {
          base[k] = Object.assign({}, (base[k] && typeof base[k] === 'object') ? base[k] : {}, v);
        } else if (isFinite(v)) {
          base[k] = v;
        }
      });
      /* v2：默认简化质量模型（忽略轮边/A臂/平衡梁质量）。
       * 旧存档没有 massModelVersion，迁到 0；用户之后可再手动调大。 */
      if (typeof saved.massModelVersion !== 'number') {
        base.unsprungMass = 0; base.unsprungInertia = 0; base.armMass = 0; base.beamMass = 0;
      }
      base.massModelVersion = 2;
    } catch (e) { /* localStorage 不可用时回退到默认 */ }
    return base;
  }

  function saveParams() {
    try { localStorage.setItem(STORAGE_KEY, JSON.stringify(state.params)); } catch (e) { /* ignore */ }
  }

  var saveTimer = null;
  function scheduleSave() {
    if (saveTimer) clearTimeout(saveTimer);
    saveTimer = setTimeout(function () { saveTimer = null; saveParams(); }, 180);
  }

  var state = {
    params: loadStoredParams(),
    preset: 'street',
    travelL: 0,
    travelR: 0,
    mode: 'opposite',
    controlMode: 'roll',
    rollAngle: 0,
    derived: { L: 0, R: 0 },
    show: { forces: true, labels: true, ic: true, ghost: true, levers: false },
    beamLocked: true,
    dynConstrainHeave: true,
    springFree: 0,
    model: null,
    evals: {},
    sweep: [],
    layout: null,
    activeBeam: null,
    vehicleAnalysis: null,
    error: null,
    Fz: 0
  };

  /* ------------------------------------------------------------------ */
  /* 参数表                                                              */
  /* ------------------------------------------------------------------ */

  var SCHEMA = [
    {
      title: '整车与载荷', note: '准静态工况',
      items: [
        { key: 'mass', label: '整车质量', unit: 'kg', min: 10, max: 5000, step: 1, dec: 0 },
        { key: 'frontRatio', label: '前轴荷比', unit: '%', min: 1, max: 99, step: 0.5, scale: 100, dec: 1 },
        { key: 'hcg', label: '重心高度', unit: 'mm', min: 0, max: 2000, step: 1 },
        { key: 'rollInertia', label: '侧倾惯量 I_roll', unit: 'kg·m²', min: 0.1, max: 1000, step: 0.1, dec: 1 },
        { key: 'rollRate0', label: '初始侧倾角速度 ω₀', unit: '°/s', min: -360, max: 360, step: 1, dec: 1 },
        { key: 'extraFz', label: '附加垂向载荷', unit: 'N', min: -50000, max: 50000, step: 10 },
        { key: 'ay', label: '侧向加速度（输入）', unit: 'g', min: -3, max: 3, step: 0.01, dec: 2 }
      ]
    },
    {
      title: '质量分布（动力学）', note: '前视多体模型 · 每个前轮',
      items: [
        { key: 'unsprungMass', label: '单轮非簧载质量', unit: 'kg', min: 0, max: 200, step: 0.5, dec: 1 },
        { key: 'unsprungInertia', label: '非簧载绕轮心惯量', unit: 'kg·m²', min: 0, max: 20, step: 0.01, dec: 2 },
        { key: 'armMass', label: '单根 A 臂质量', unit: 'kg', min: 0, max: 100, step: 0.1, dec: 1 },
        { key: 'beamMass', label: '平衡梁质量', unit: 'kg', min: 0, max: 200, step: 0.5, dec: 1 }
      ]
    },
    {
      title: '轮胎与车轮',
      items: [
        { key: 'R', label: '轮胎半径', unit: 'mm', min: 50, max: 800, step: 1 },
        { key: 'tireW', label: '轮胎宽度', unit: 'mm', min: 20, max: 600, step: 1 },
        { key: 'dW', label: '下球头→轮心', unit: 'mm', min: 0, max: 1000, step: 1 },
        { key: 'spindle', label: '轮心横向偏距', unit: 'mm', min: -300, max: 300, step: 1 },
        { key: 'camber0', label: '静态外倾角', unit: '°', min: -30, max: 30, step: 0.1, dec: 1 }
      ]
    },
    {
      title: '硬点坐标', note: 'x 向车外 · y 离地',
      type: 'points',
      items: [
        { key: 'A', label: 'A 下臂内铰点' },
        { key: 'B', label: 'B 上臂内铰点' }
      ]
    },
    {
      title: '连杆长度 / 设计角',
      items: [
        { key: 'L1', label: '下臂长 L₁', unit: 'mm', min: 10, max: 2000, step: 1 },
        { key: 'theta1', label: '下臂设计角 θ₁', unit: '°', min: -90, max: 90, step: 0.1, dec: 1 },
        { key: 'L2', label: '上臂长 L₂', unit: 'mm', min: 10, max: 2000, step: 1 },
        { key: 'theta2', label: '上臂设计角 θ₂', unit: '°', min: -90, max: 90, step: 0.1, dec: 1 }
      ]
    },
    {
      title: '平衡梁 / 弹簧',
      items: [
        { key: 'beamLength', label: '平衡梁全长', unit: 'mm', min: 100, max: 2000, step: 5 },
        { key: 'beamY', label: '梁枢轴高度', unit: 'mm', min: 0, max: 1500, step: 5 },
        { key: 'springPos', label: '弹簧下支点距 A', unit: 'mm', min: 0, max: 800, step: 1 },
        { key: 'springRate', label: '弹簧刚度', unit: 'N/mm', min: 0.1, max: 2000, step: 0.1, dec: 1 },
        { key: 'damping', label: '阻尼系数', unit: 'N·s/mm', min: 0, max: 100, step: 0.1, dec: 1 }
      ]
    }
  ];

  function numDec(item) {
    if (item.dec != null) return item.dec;
    if (item.step >= 1) return 0;
    return item.step < 0.1 ? 2 : 1;
  }

  function fieldHtml(item) {
    var scale = item.scale || 1;
    var dec = numDec(item);
    var val = getPath(state.params, item.key);
    return '<div class="field">' +
      '<input type="number" data-key="' + item.key + '" data-scale="' + scale +
      '" data-min="' + item.min + '" data-max="' + item.max + '" data-dec="' + dec +
      '" step="' + item.step + '" value="' + (val * scale).toFixed(dec) + '">' +
      '<span class="u">' + (item.unit || '') + '</span></div>';
  }

  function buildInputs() {
    var html = '<div class="joint-note">参数会自动保存在本机浏览器，刷新/重开后恢复；点「重置」恢复出厂默认。</div>';
    SCHEMA.forEach(function (g) {
      html += '<div class="group"><div class="group-title"><span>' + g.title + '</span><em>' + (g.note || '') + '</em></div>';
      if (g.type === 'points') {
        html += '<div class="point-row point-head"><label></label><span>x</span><span>y</span></div>';
        g.items.forEach(function (item) {
          html += '<div class="point-row"><label>' + item.label + '</label>' +
            '<div class="field"><input type="number" data-key="' + item.key + '.x" data-scale="1" data-min="-2000" data-max="5000" data-dec="0" step="1" value="' + getPath(state.params, item.key + '.x').toFixed(0) + '"></div>' +
            '<div class="field"><input type="number" data-key="' + item.key + '.y" data-scale="1" data-min="-2000" data-max="3000" data-dec="0" step="1" value="' + getPath(state.params, item.key + '.y').toFixed(0) + '"></div>' +
            '</div>';
        });
      } else {
        g.items.forEach(function (item) {
          html += '<div class="row"><label>' + item.label + '</label>' + fieldHtml(item) + '</div>';
        });
      }
      if (g.extra) {
        g.extra.forEach(function (item) {
          html += '<div class="row"><label>' + item.label + '</label>' + fieldHtml(item) + '</div>';
        });
      }
      html += '</div>';
    });
    $('paramGroups').innerHTML = html;
  }

  function syncInputs() {
    var inputs = $('paramGroups').querySelectorAll('input[data-key]');
    Array.prototype.forEach.call(inputs, function (inp) {
      var scale = +inp.dataset.scale || 1;
      var dec = +inp.dataset.dec;
      inp.value = (getPath(state.params, inp.dataset.key) * scale).toFixed(dec);
    });
  }

  /* ------------------------------------------------------------------ */
  /* 计算                                                                */
  /* ------------------------------------------------------------------ */

  /* 弹簧预载标定：解 Q_ty(springFree)=0，使静力位形与多体动力学自洽。
   * 只影响预载（自由长度），几何/刚度不变。 */
  function calibrateSpringFree(free0) {
    var saved = state.springFree;
    var qty = function (free) {
      state.springFree = free;
      var lay = computeRollLayout(0, 0, false);
      if (!lay) return null;
      var d = computeDynamics(lay, { balanced: false }, [0, 0, 0]);
      return (d && !d.failed) ? d.Q[0] : null;
    };
    var f0 = qty(free0);
    if (f0 == null || Math.abs(f0) < 0.5) { state.springFree = saved; return free0; }
    var x0 = free0, y0 = f0;
    var x1 = free0 + 1.0, y1 = qty(x1);
    if (y1 == null) { state.springFree = saved; return free0; }
    for (var i = 0; i < 7; i++) {
      var den = y1 - y0;
      if (Math.abs(den) < 1e-9) break;
      var x2 = x1 - y1 * (x1 - x0) / den;
      x2 = Math.max(free0 - 25, Math.min(free0 + 25, x2));
      var y2 = qty(x2);
      if (y2 == null) break;
      if (Math.abs(y2) < 0.2) { state.springFree = saved; return x2; }
      x0 = x1; y0 = y1; x1 = x2; y1 = y2;
    }
    state.springFree = saved;
    return x1;
  }

  function rebuild() {
    var p = state.params;
    var t1 = (p.theta1 || 0) * DEG;
    var t2 = (p.theta2 || 0) * DEG;
    p.C0 = {
      x: p.A.x + (p.L1 || 330) * Math.cos(t1),
      y: p.A.y + (p.L1 || 330) * Math.sin(t1)
    };
    p.D0 = {
      x: p.B.x + (p.L2 || 198) * Math.cos(t2),
      y: p.B.y + (p.L2 || 198) * Math.sin(t2)
    };
    p.springTop = {
      x: (p.beamLength || 890) / 2,
      y: p.beamY || 640
    };
    p.springFrac = Math.min(0.98, Math.max(0.05, (p.springPos || 205) / Math.max(1, p.L1 || 330)));
    state.model = Core.createModel(p);
    if (!state.model.ok) {
      state.error = state.model.error;
      state.evals = {};
      state.layout = null;
      state.sweep = [];
      return;
    }
    state.error = null;
    state.Fz = p.mass * Core.G * p.frontRatio / 2 + p.extraFz;
    state.evals.static0 = state.model.evaluate(0, { Fz: state.Fz, Fy: 0, unsprungMass: p.unsprungMass || 0, armMass: p.armMass || 0 });
    var ev0 = state.evals.static0;
    state.springFree = ev0.pose.springLen + (ev0.forces ? ev0.forces.Fs : 0) / p.springRate;
    state.sweep = state.model.sweep(-80, 80, 2, { Fz: state.Fz, Fy: wheelFy(), unsprungMass: p.unsprungMass || 0, armMass: p.armMass || 0 });
    state.sweep.forEach(function (sp) {
      sp.springForce = p.springRate * (state.springFree - sp.springLen);
    });
    refresh();
  }

  var activeTimer = null;
  function scheduleActiveBeam() {
    if (activeTimer) { clearTimeout(activeTimer); activeTimer = null; }
    state.activeBeam = null;
    if (!(state.controlMode === 'roll' && state.layout && Math.abs(state.layout.Mext) > BAL_TOL_M)) return;
    var phi = state.layout.phi;
    activeTimer = setTimeout(function () {
      activeTimer = null;
      if (!state.layout || Math.abs(state.layout.phi - phi) > 1e-12) return;
      state.activeBeam = solveActiveBeam(phi);
      syncDerivedUI();
      renderHud();
      renderResults();
      renderChassisFBD();
      renderDetails();
    }, 120);
  }

  function refresh() {
    if (!state.model || !state.model.ok) return;
    var p = state.params;
    if (state.controlMode === 'roll') {
      state.layout = computeRollLayout();
      if (state.layout) state.derived = { L: state.layout.tL, R: state.layout.tR };
    } else {
      state.evals.L = state.model.evaluate(state.travelL, { Fz: state.Fz, Fy: wheelFy(), unsprungMass: p.unsprungMass || 0, armMass: p.armMass || 0 });
      state.evals.R = state.model.evaluate(state.travelR, { Fz: state.Fz, Fy: wheelFy(), unsprungMass: p.unsprungMass || 0, armMass: p.armMass || 0 });
      state.layout = computeLayout();
      state.derived = { L: state.travelL, R: state.travelR };
    }
    scheduleActiveBeam();
    syncDerivedUI();
  }

  /*
   * 地面参考系：
   * 车身坐标系中两侧接地点 CP 的 y 不同 -> 车身需平移 + 旋转，使两点都落在地面 y=0。
   * 旋转 φ 由 tanφ = (yR - yL) / (xL - xR) 求得 (xL = -xR)，平移 ty 由右接地点反求。
   */
  function computeLayout() {
    var p = state.params;
    var evL = state.evals.L, evR = state.evals.R;
    if (!evL || !evR) return null;
    var poseL = evL.pose, poseR = evR.pose;
    var xL = -poseL.CP.x, xR = poseR.CP.x;
    var yL = poseL.CP.y, yR = poseR.CP.y;
    var den = xL - xR;
    var phi = Math.abs(den) < 1e-6 ? 0 : Math.atan((yR - yL) / den);
    var c = Math.cos(phi), s = Math.sin(phi);
    var ty = -(xR * s + yR * c);
    var beta = state.beamLocked ? 0 : solveBeamBetaMoment(poseL, poseR, phi);
    return buildLayout(poseL, poseR, phi, ty, beta, state.travelL, state.travelR);
  }

  /* 左右轮侧向力：按轮荷比例分配（等 μ / 等侧偏角）
   *   ΣFy = -m·ay,  Fy_i = -m·ay · Fz_i/ΣFz = -ay · Fz_i
   * Fz_i 本身受 Fy_i 影响（下臂力矩平衡），所以做不动点迭代至收敛。 */
  function loadBoth(poseL, poseR, phi, bp) {
    var ay = state.params.ay || 0;
    var flat = 2 * state.Fz * ay;      // 前轴离心力 F_lat = W·ay（有符号）
    var fyL = -flat / 2, fyR = -flat / 2;
    var l = null, r = null, it = 0, err = 0;
    for (it = 0; it < 40; it++) {
      l = solveCornerLoad(poseL, true, phi, bp.PL, fyL);
      r = solveCornerLoad(poseR, false, phi, bp.PR, fyR);
      if (!l || !r) return null;
      if (Math.abs(flat) < 1e-9) { err = 0; break; }
      var sum = l.Fz + r.Fz;
      if (sum < 1e-6) return null;
      /* 强制 ΣFy = −F_lat：按轮荷比例分配总摩擦力 */
      var nL = -flat * l.Fz / sum;
      var nR = -flat * r.Fz / sum;
      err = Math.max(Math.abs(nL - fyL), Math.abs(nR - fyR));
      var w = 0.65;
      fyL += w * (nL - fyL);
      fyR += w * (nR - fyR);
      if (err < 0.02) { fyL = nL; fyR = nR; break; }
    }
    l = solveCornerLoad(poseL, true, phi, bp.PL, fyL);
    r = solveCornerLoad(poseR, false, phi, bp.PR, fyR);
    if (!l || !r) return null;
    var total = l.Fz + r.Fz;
    return {
      l: l, r: r, total: total,
      FyL: l.FyGround, FyR: r.FyGround,
      flat: -(l.FyGround + r.FyGround),
      flatTarget: flat,
      muL: l.Fz > 1 ? Math.abs(l.FyGround) / l.Fz : 0,
      muR: r.Fz > 1 ? Math.abs(r.FyGround) / r.Fz : 0,
      iter: it, conv: err
    };
  }

  /* 侧倾控制：给定车身侧倾角，求升沉使前轴垂向合力 = 重力，并反解左右行程 */
  function computeRollLayout(phiArg, betaOverride, commit) {
    var phi = (phiArg != null) ? phiArg : state.rollAngle * DEG;
    var doCommit = commit !== false;
    var W = 2 * state.Fz;
    var self = state.model;
    var cache = function (ty) {
      var tL = travelFor('L', phi, ty), tR = travelFor('R', phi, ty);
      if (tL == null || tR == null) return null;
      var pl = self.poseAt(tL), pr = self.poseAt(tR);
      var beta = (betaOverride != null) ? betaOverride :
        (state.beamLocked ? 0 : solveBeamBetaMoment(pl, pr, phi));
      var bp = beamPoints(beta);
      var pair = loadBoth(pl, pr, phi, bp);
      if (!pair) return null;
      return { tL: tL, tR: tR, pl: pl, pr: pr, beta: beta, pair: pair, fl: pair.l, fr: pair.r, total: pair.total };
    };

    /* 先求两侧接地点可达的升沉交集，避免在无效区间内二分 */
    var tLo = -350, tHi = 350;
    var ct = function (mir, t) {
      var cp = self.poseAt(t).CP;
      return -(mir * cp.x * Math.sin(phi) + cp.y * Math.cos(phi));
    };
    var aL = ct(-1, tLo), bL = ct(-1, tHi), aR = ct(1, tLo), bR = ct(1, tHi);
    var lo = Math.max(Math.min(aL, bL), Math.min(aR, bR));
    var hi = Math.min(Math.max(aL, bL), Math.max(aR, bR));
    if (!isFinite(lo) || !isFinite(hi) || hi < lo) return bestEffortLayout();
    var guard = 0;
    var A = cache(lo), B = cache(hi);
    while (A && A.total < W && guard++ < 14) { lo -= 6; A = cache(lo); }
    while (B && B.total > W && guard++ < 14) { hi += 6; B = cache(hi); }
    if (!A || !B) return bestEffortLayout();

    if ((A.total - W) * (B.total - W) > 0) {
      var found = null;
      for (var tt = -300; tt <= 300; tt += 2) {
        var C0 = cache(tt);
        if (!C0) continue;
        if (found && (found.v - W) * (C0.total - W) <= 0) {
          lo = found.ty; hi = tt; A = cache(lo); B = C0; break;
        }
        found = { ty: tt, v: C0.total };
      }
      if (!A || !B) return bestEffortLayout();
    }

    for (var i = 0; i < 32; i++) {
      var mid = (lo + hi) / 2, M = cache(mid);
      if (!M) { hi = mid; continue; }
      if (M.total > W) lo = mid; else hi = mid;
    }
    var ty = (lo + hi) / 2, R = cache(ty);
    if (!R) return bestEffortLayout();
    return finishLayout(R, ty, true);

    function finishLayout(R, ty, solved) {
      if (doCommit) {
        state.evals.L = self.evaluate(R.tL, { Fz: state.Fz, Fy: wheelFy(), unsprungMass: state.params.unsprungMass || 0, armMass: state.params.armMass || 0 });
        state.evals.R = self.evaluate(R.tR, { Fz: state.Fz, Fy: wheelFy(), unsprungMass: state.params.unsprungMass || 0, armMass: state.params.armMass || 0 });
      }
      var lay = buildLayout(R.pl, R.pr, phi, ty, R.beta, R.tL, R.tR, R.pair);
      lay.solved = !!solved;
      lay.totalFz = R.total;
      lay.vertError = R.total - W;
      return lay;
    }

    /* 垂向无法严格平衡时：取最接近 W 的升沉，仍给出当前姿态与所需力矩 */
    function bestEffortLayout() {
      var best = null, bestErr = Infinity, t;
      for (t = -340; t <= 340; t += 10) {
        var C = cache(t);
        if (!C) continue;
        var e = Math.abs(C.total - W);
        if (e < bestErr) { bestErr = e; best = { ty: t, C: C }; }
      }
      if (!best) return null;
      return finishLayout(best.C, best.ty, false);
    }
  }

  /* 主动平衡梁：在当前 φ 下，求使整车侧倾力矩回到零的梁角 β_eq，
   * 并给出“额外”需要施加在梁上的力矩：
   *   ΔM_beam = M_hold(β_eq) − M_hold(β_now)
   *           = [−ΣM_spring(β_eq)] − [−ΣM_spring(β_now)]
   * 也就是相对当前平衡梁状态（锁止/自由）还要多给的力矩。
   * 它通过改变左右弹簧长度/轮荷分配，间接把 Mext 调到 0；逆时针为正。 */
  function solveActiveBeam(phi) {
    var LIM = 20 * DEG;
    var evals = 0;
    var evalAt = function (b) {
      evals++;
      var L = computeRollLayout(phi, b, false);
      if (!L || !isFinite(L.Mext) || Math.abs(L.Mext) > 1e6) return null;
      return { b: b, lay: L, m: L.Mext };
    };
    var pack = function (q, ok, atLimit) {
      var hold = -q.lay.beam.Msum;
      return {
        beta: q.b, Msum: q.lay.beam.Msum, Mact: hold,
        Mextra: ok ? (p0.lay.beam.Msum - q.lay.beam.Msum) : null,
        Msum0: p0.lay.beam.Msum, MsumEq: q.lay.beam.Msum,
        residual: q.m, vertError: q.lay.vertError, vertSolved: q.lay.solved,
        balanced: ok, converged: ok, evals: evals, atLimit: !!atLimit
      };
    };

    var b0 = state.layout ? state.layout.beam.beta : 0;
    var p0 = evalAt(b0);
    if (!p0) return null;
    if (Math.abs(p0.m) < BEAM_TOL_M) return pack(p0, true, false);

    /* 先试左右各 1°，选残余下降的一侧作为搜索方向 */
    var step = 1 * DEG;
    var cands = [];
    [b0 + step, b0 - step].forEach(function (b) {
      if (b < -LIM || b > LIM) return;
      var q = evalAt(b);
      if (q) cands.push(q);
    });
    if (!cands.length) return null;
    cands.sort(function (a, b) { return Math.abs(a.m) - Math.abs(b.m); });
    var best = Math.abs(cands[0].m) < Math.abs(p0.m) ? cands[0] : p0;
    if (Math.abs(best.m) < BEAM_TOL_M) return pack(best, true, false);

    var dir = (cands[0].b >= b0) ? 1 : -1;
    var prev = p0, q = cands[0];
    if (q.b !== b0 + dir * step) { prev = q; q = p0; } // keep prev closest to b0
    /* 沿选定方向逐步走，找符号变化 */
    var lo = null, hi = null;
    var b = b0;
    for (var k = 1; k <= 20; k++) {
      b = b0 + dir * k * step;
      if (b < -LIM || b > LIM) break;
      var cur = evalAt(b);
      if (!cur) break;
      if (Math.abs(cur.m) < Math.abs(best.m)) best = cur;
      if (Math.abs(cur.m) < BEAM_TOL_M) return pack(cur, true, false);
      if (prev.m * cur.m <= 0) { lo = prev; hi = cur; break; }
      /* 残余开始爆炸式增大：说明已经越过可行区，停止 */
      if (Math.abs(cur.m) > 50000 && Math.abs(cur.m) > 4 * Math.abs(prev.m)) break;
      prev = cur;
    }

    if (lo && hi) {
      for (var i = 0; i < 14; i++) {
        var mid = (lo.b + hi.b) / 2;
        var pm = evalAt(mid);
        if (!pm) break;
        if (Math.abs(pm.m) < Math.abs(best.m)) best = pm;
        if (Math.abs(pm.m) < BEAM_TOL_M) break;
        if (lo.m * pm.m <= 0) hi = pm; else lo = pm;
      }
    }

    var ok = Math.abs(best.m) < BEAM_TOL_M;
    return pack(best, ok, Math.abs(Math.abs(best.b) - LIM) < 1e-9);
  }

  function travelFor(side, phi, ty) {
    var mir = side === 'L' ? -1 : 1;
    var g = function (t) {
      var cp = state.model.poseAt(t).CP;
      return mir * cp.x * Math.sin(phi) + cp.y * Math.cos(phi) + ty;
    };
    var lo = -350, hi = 350;
    var glo = g(lo), ghi = g(hi);
    if (!isFinite(glo) || !isFinite(ghi) || glo * ghi > 0) return null;
    for (var i = 0; i < 34; i++) {
      var mid = (lo + hi) / 2, gm = g(mid);
      if (glo * gm <= 0) { hi = mid; ghi = gm; }
      else { lo = mid; glo = gm; }
    }
    return (lo + hi) / 2;
  }

  function buildLayout(poseL, poseR, phi, ty, beta, tL, tR, pairArg) {
    var p = state.params;
    var c = Math.cos(phi), s = Math.sin(phi);
    var rot = function (v) { return { x: v.x * c - v.y * s, y: v.x * s + v.y * c }; };
    var tr = function (pt) { return { x: pt.x * c - pt.y * s, y: pt.x * s + pt.y * c + ty }; };

    var bp = beamPoints(beta);
    var pair = pairArg || loadBoth(poseL, poseR, phi, bp);
    var left = makeSide(poseL, true, phi, rot, tr, bp.PL, pair ? pair.l.FyGround : wheelFy(), pair ? pair.l : null);
    var right = makeSide(poseR, false, phi, rot, tr, bp.PR, pair ? pair.r.FyGround : wheelFy(), pair ? pair.r : null);

    var sp = state.model.staticPose;
    var ty0 = -sp.CP.y;
    var w0 = { x: sp.W.x, y: sp.W.y + ty0 };
    left.halfTrack = Math.abs(left.W.x) - Math.abs(w0.x);
    right.halfTrack = Math.abs(right.W.x) - Math.abs(w0.x);
    left.ev = state.evals.L; right.ev = state.evals.R;

    var rcGround = tr({ x: 0, y: (state.evals.R ? state.evals.R.rcY : 0) });

    /* 力矩平衡（对地面中心线，N·mm -> N·m） */
    var Msusp = (left.CP.x * (left.FzGround || 0) + right.CP.x * (right.FzGround || 0)) / 1000;
    var Mgrav = (2 * state.Fz * p.hcg * Math.sin(phi)) / 1000;
    var Flat = pair ? pair.flat : 2 * state.Fz * (p.ay || 0);
    var FlatTarget = 2 * state.Fz * (p.ay || 0);
    var Mlat = -Flat * p.hcg * Math.cos(phi) / 1000;
    var Wtot = 2 * state.Fz;
    var Mext = -(Msusp + Mgrav + Mlat);
    var ayEq = (Wtot * p.hcg) ? Mext * 1000 / (Wtot * p.hcg) : 0;
    var balanced = Math.abs(Mext) < BAL_TOL_M;

    /* 平衡梁：左右弹簧对枢轴的力矩 */
    var ML = 0, MR = 0;
    if (left.body && right.body) {
      var FL = { x: -left.body.Fs * left.body.eS.x, y: -left.body.Fs * left.body.eS.y };
      var FR = { x: -right.body.Fs * right.body.eS.x, y: -right.body.Fs * right.body.eS.y };
      var rL = { x: bp.PL.x - bp.pivot.x, y: bp.PL.y - bp.pivot.y };
      var rR = { x: bp.PR.x - bp.pivot.x, y: bp.PR.y - bp.pivot.y };
      ML = (rL.x * FL.y - rL.y * FL.x) / 1000;
      MR = (rR.x * FR.y - rR.y * FR.x) / 1000;
    }

    return {
      phi: phi, ty: ty, rot: rot, tr: tr,
      left: left, right: right, tL: tL, tR: tR,
      beam: {
        beta: beta, PL: bp.PL, PR: bp.PR, pivot: bp.pivot,
        ML: ML, MR: MR, Msum: ML + MR
      },
      rcGround: rcGround,
      trackChange: left.halfTrack + right.halfTrack,
      Msusp: Msusp, Mgrav: Mgrav, Mlat: Mlat, Flat: Flat, FlatTarget: FlatTarget,
      Mext: Mext, MbeamAdd: Mext, balanced: balanced, ayEq: ayEq,
      lateral: pair ? {
        FyL: pair.FyL, FyR: pair.FyR, muL: pair.muL, muR: pair.muR,
        flat: pair.flat, target: FlatTarget, iter: pair.iter, conv: pair.conv
      } : null,
      totalFz: (left.FzGround || 0) + (right.FzGround || 0)
    };
  }

  function beamPoints(beta) {
    var p = state.params, L = p.springTop.x, yB = p.springTop.y;
    return {
      PL: { x: -L * Math.cos(beta), y: yB - L * Math.sin(beta) },
      PR: { x: L * Math.cos(beta), y: yB + L * Math.sin(beta) },
      pivot: { x: 0, y: yB }
    };
  }

  function springLenAt(pose, mirror, Pbody) {
    var bm = mirror ? -1 : 1;
    var S = { x: bm * pose.S.x, y: pose.S.y };
    return Math.hypot(S.x - Pbody.x, S.y - Pbody.y);
  }

  function solveBeamBeta(poseL, poseR) {
    var p = state.params, L = p.springTop.x, yB = p.springTop.y;
    var f = function (b) {
      var PL = { x: -L * Math.cos(b), y: yB - L * Math.sin(b) };
      var PR = { x: L * Math.cos(b), y: yB + L * Math.sin(b) };
      return springLenAt(poseL, true, PL) - springLenAt(poseR, false, PR);
    };
    var lo = -20 * DEG, hi = 20 * DEG;
    var flo = f(lo), fhi = f(hi), i, mid, fm;
    if (flo * fhi > 0) return Math.abs(flo) < Math.abs(fhi) ? lo : hi;
    for (i = 0; i < 60; i++) {
      mid = (lo + hi) / 2; fm = f(mid);
      if (flo * fm <= 0) { hi = mid; fhi = fm; }
      else { lo = mid; flo = fm; }
    }
    return (lo + hi) / 2;
  }

  /* 自由平衡梁：绕枢轴力矩为零（比“等长”更严格） */
  function pivotMomentAt(poseL, poseR, phi, beta) {
    var bp = beamPoints(beta);
    var FyG = wheelFy();
    var fl = solveCornerLoad(poseL, true, phi, bp.PL, FyG);
    var fr = solveCornerLoad(poseR, false, phi, bp.PR, FyG);
    if (!fl || !fr) return null;
    var FPL = { x: -fl.springForce * fl.f.eS.x, y: -fl.springForce * fl.f.eS.y };
    var FPR = { x: -fr.springForce * fr.f.eS.x, y: -fr.springForce * fr.f.eS.y };
    var rL = { x: bp.PL.x - bp.pivot.x, y: bp.PL.y - bp.pivot.y };
    var rR = { x: bp.PR.x - bp.pivot.x, y: bp.PR.y - bp.pivot.y };
    return (rL.x * FPL.y - rL.y * FPL.x) + (rR.x * FPR.y - rR.y * FPR.x);
  }

  function solveBeamBetaMoment(poseL, poseR, phi) {
    var b0 = solveBeamBeta(poseL, poseR);
    var m0 = pivotMomentAt(poseL, poseR, phi, b0);
    if (m0 == null || Math.abs(m0) < 1) return b0;
    var b1 = b0 + (m0 > 0 ? -0.4 : 0.4) * DEG;
    var m1 = pivotMomentAt(poseL, poseR, phi, b1);
    if (m1 == null) return b0;
    for (var i = 0; i < 8; i++) {
      var den = m1 - m0;
      if (Math.abs(den) < 1e-9) break;
      var b2 = b1 - m1 * (b1 - b0) / den;
      b2 = Math.max(-15 * DEG, Math.min(15 * DEG, b2));
      var m2 = pivotMomentAt(poseL, poseR, phi, b2);
      if (m2 == null) break;
      if (Math.abs(m2) < 1) return b2;
      b0 = b1; m0 = m1; b1 = b2; m1 = m2;
    }
    return b1;
  }

  /* 由弹簧长度反求该位置的轮荷（车身坐标，轮荷为地面垂向分量） */
  function solveCornerLoad(pose, mirror, phi, Pbody, FyGround) {
    var p = state.params, bm = mirror ? -1 : 1;
    var bg = {
      A: { x: bm * p.A.x, y: p.A.y },
      B: { x: bm * p.B.x, y: p.B.y },
      C: { x: bm * pose.C.x, y: pose.C.y },
      D: { x: bm * pose.D.x, y: pose.D.y },
      CP: { x: bm * pose.CP.x, y: pose.CP.y },
      W: { x: bm * pose.W.x, y: pose.W.y },
      S: { x: bm * pose.S.x, y: pose.S.y },
      P: Pbody
    };
    var Ls = springLenAt(pose, mirror, Pbody);
    var target = Math.max(0, p.springRate * (state.springFree - Ls));
    var FyG = FyGround || 0;
    var ev = function (FzG) {
      var fe = {
        x: FyG * Math.cos(phi) + FzG * Math.sin(phi),
        y: -FyG * Math.sin(phi) + FzG * Math.cos(phi)
      };
      return { fe: fe, f: state.model.solveForces(bg, fe, { mass: p.unsprungMass || 0 }, { lower: p.armMass || 0, upper: p.armMass || 0 }) };
    };
    var lo = 0, hi = Math.max(2.5 * state.Fz, 5000), guard = 0;
    var A0 = ev(lo), B0 = ev(hi);
    if (!A0.f || !B0.f) return null;
    while (B0.f.Fs < target && guard++ < 8) { hi *= 1.6; B0 = ev(hi); }
    for (var i = 0; i < 32; i++) {
      var mid = (lo + hi) / 2, M = ev(mid);
      if (!M.f) return null;
      if (M.f.Fs < target) lo = mid; else hi = mid;
    }
    var Fz = (lo + hi) / 2, S = ev(Fz);
    if (!S.f) return null;
    return { Fz: Fz, fe: S.fe, f: S.f, Ls: Ls, springForce: S.f.Fs, bg: bg, FyGround: FyGround || 0 };
  }

  function makeSide(pose, mirror, phi, rot, tr, Pbody, FyGround, solOverride) {
    var p = state.params, bm = mirror ? -1 : 1;
    var vG = rot({ x: bm * pose.v.x, y: pose.v.y });
    var gammaRot = Math.atan2(vG.x, vG.y);

    var s = {
      mirror: mirror,
      A: tr({ x: bm * p.A.x, y: p.A.y }),
      B: tr({ x: bm * p.B.x, y: p.B.y }),
      C: tr({ x: bm * pose.C.x, y: pose.C.y }),
      D: tr({ x: bm * pose.D.x, y: pose.D.y }),
      W: tr({ x: bm * pose.W.x, y: pose.W.y }),
      CP: tr({ x: bm * pose.CP.x, y: pose.CP.y }),
      S: tr({ x: bm * pose.S.x, y: pose.S.y }),
      P: tr(Pbody),
      Pbody: Pbody,
      u: rot({ x: bm * pose.u.x, y: pose.u.y }),
      gamma: gammaRot,
      v: vG,
      camberGround: (mirror ? -gammaRot : gammaRot) / DEG,
      R: p.R, tireW: p.tireW, dW: p.dW,
      pose: pose
    };

    var sol = solOverride || solveCornerLoad(pose, mirror, phi, Pbody, FyGround);
    if (sol) {
      s.springLen = sol.Ls;
      s.springForce = sol.springForce;
      s.FzGround = sol.Fz;
      s.FyGround = sol.FyGround != null ? sol.FyGround : (FyGround || 0);
      s.bg = sol.bg;
      s.body = {
        FC: sol.f.FC, RA: sol.f.RA, eU: sol.f.eU, eS: sol.f.eS,
        Fu: sol.f.Fu, Fs: sol.f.Fs, Fext: sol.f.Fext
      };
      s.f = {
        Fu: sol.f.Fu, Fs: sol.f.Fs, residual: sol.f.residual,
        FC: rot(sol.f.FC), RA: rot(sol.f.RA), eS: rot(sol.f.eS), eU: rot(sol.f.eU),
        magUpper: sol.f.magUpper, magLower: sol.f.magLower,
        magSpring: sol.f.magSpring, magRA: sol.f.magRA
      };
    }
    return s;
  }

  /* ------------------------------------------------------------------ */
  /* 整车自由体受力 + 动力学                                              */
  /* ------------------------------------------------------------------ */

  /* ------------------------------------------------------------------ */
  /* 前视多体动力学（不是整车单刚体）                                     */
  /*                                                                     */
  /* 广义坐标 q = [ty, φ, β]：                                           */
  /*   ty  车身参考点升沉 mm                                             */
  /*   φ   车身侧倾角 rad（逆时针为正）                                  */
  /*   β   平衡梁相对车身的转角 rad（仅平衡梁解锁时；锁止时 q 只有 2 个） */
  /* 约束：左右接地点始终贴地 CP_y = 0，所以每个 φ/ty 对应唯一的轮跳。   */
  /* 构件：簧上质量、左右轮边（轮胎+轮毂+转向节）、4 根 A 臂、平衡梁。    */
  /* 力元：两根弹簧 + 线性阻尼。                                          */
  /*                                                                     */
  /* 方程：M(q)·q̈ + c(q,q̇) = Q(q,q̇)                                     */
  /*   M = Σ [m·JᵀJ + I·θ'θ'ᵀ]                                           */
  /*   c = Σ [m·Jᵀ(H:q̇q̇) + I·θ'(θ'':q̇q̇)]                               */
  /*   Q = 重力 + 侧向惯性力 + 地面侧向力 + 弹簧/阻尼广义力               */
  /* 雅可比 J、二阶导 H/θ'' 用中心差分；位置约束由 travelFor 精确反解。   */
  /* ------------------------------------------------------------------ */

  function massModel() {
    var p = state.params;
    var Mtot = Math.max(0.001, (p.mass || 0) * (p.frontRatio || 0.5));
    var mu = Math.max(0, p.unsprungMass || 0);
    var ma = Math.max(0, p.armMass || 0);
    var mb = Math.max(0, p.beamMass || 0);
    var ms = Mtot - 2 * mu - 4 * ma - mb;
    var warn = null;
    if (ms < 0.05 * Mtot) {
      ms = 0.05 * Mtot;
      warn = '质量分配超过前轴总质量，簧上质量已按 5% 计算';
    }

    var sp = state.model.staticPose;
    var ty0 = -sp.CP.y;
    var yW = sp.W.y + ty0;
    var yAL = (p.A.y + sp.C.y) / 2 + ty0;
    var yAU = (p.B.y + sp.D.y) / 2 + ty0;
    var yBeam = p.springTop.y + ty0;
    var sumOther = 2 * mu * yW + 2 * ma * (yAL + yAU) + mb * yBeam;
    var ySground = (Mtot * p.hcg - sumOther) / ms;
    var ySbody = ySground - ty0;
    if (!isFinite(ySbody)) ySbody = p.hcg - ty0;

    var L1 = Math.hypot(sp.C.x - p.A.x, sp.C.y - p.A.y) / 1000;
    var L2 = Math.hypot(sp.D.x - p.B.x, sp.D.y - p.B.y) / 1000;
    var Lb = Math.max(0.01, (p.beamLength || 2 * p.springTop.x) / 1000);

    return {
      Mtot: Mtot, ms: ms, mu: mu, ma: ma, mb: mb,
      Is: Math.max(0.001, p.rollInertia || 30),
      Iu: Math.max(0, p.unsprungInertia || 0),
      Ia1: ma * L1 * L1 / 12, Ia2: ma * L2 * L2 / 12,
      Ib: mb * Lb * Lb / 12,
      ySbody: ySbody, ySground: ySground, ty0: ty0,
      warn: warn,
      cgWarn: (ySground < 0 || ySground > 3000) ? '按质量分布反推的簧上质心高度异常，请检查 hcg / 质量参数' : null
    };
  }

  /* 给定 (ty, φ, β) 的纯运动学快照（不求解弹簧力） */
  function kinLayout(ty, phi, beta) {
    var p = state.params;
    var tL = travelFor('L', phi, ty);
    var tR = travelFor('R', phi, ty);
    if (tL == null || tR == null) return null;
    var pl = state.model.poseAt(tL), pr = state.model.poseAt(tR);
    var c = Math.cos(phi), s = Math.sin(phi);
    var tr = function (pt) { return { x: pt.x * c - pt.y * s, y: pt.x * s + pt.y * c + ty }; };
    var bp = beamPoints(beta);
    var side = function (pose, mirror) {
      var bm = mirror ? -1 : 1;
      var P = function (pt) { return tr({ x: bm * pt.x, y: pt.y }); };
      return {
        A: P(p.A), B: P(p.B), C: P(pose.C), D: P(pose.D),
        W: P(pose.W), CP: P(pose.CP), S: P(pose.S)
      };
    };
    var L = side(pl, true), R = side(pr, false);
    var mm = massModel();
    var PL = tr(bp.PL), PR = tr(bp.PR), PV = tr(bp.pivot);

    return {
      ty: ty, phi: phi, beta: beta, tL: tL, tR: tR,
      cg: tr({ x: 0, y: mm.ySbody }),
      AL: L.A, CL: L.C, AR: R.A, CR: R.C,
      BL: L.B, DL: L.D, BR: R.B, DR: R.D,
      LCGL: { x: (L.A.x + L.C.x) / 2, y: (L.A.y + L.C.y) / 2 },
      RCGL: { x: (R.A.x + R.C.x) / 2, y: (R.A.y + R.C.y) / 2 },
      UCGL: { x: (L.B.x + L.D.x) / 2, y: (L.B.y + L.D.y) / 2 },
      UCGR: { x: (R.B.x + R.D.x) / 2, y: (R.B.y + R.D.y) / 2 },
      PL: PL, PR: PR, PV: PV,
      WL: L.W, WR: R.W, CPL: L.CP, CPR: R.CP, SL: L.S, SR: R.S,
      thBody: phi,
      thLowerL: Math.atan2(L.C.y - L.A.y, L.C.x - L.A.x),
      thLowerR: Math.atan2(R.C.y - R.A.y, R.C.x - R.A.x),
      thUpperL: Math.atan2(L.D.y - L.B.y, L.D.x - L.B.x),
      thUpperR: Math.atan2(R.D.y - R.B.y, R.D.x - R.B.x),
      thKnuckleL: Math.atan2(L.D.y - L.C.y, L.D.x - L.C.x),
      thKnuckleR: Math.atan2(R.D.y - R.C.y, R.D.x - R.C.x),
      thBeam: phi + beta,
      springL: Math.hypot(PL.x - L.S.x, PL.y - L.S.y),
      springR: Math.hypot(PR.x - R.S.x, PR.y - R.S.y)
    };
  }

  var DYN_PKEYS = ['cg', 'AL', 'CL', 'AR', 'CR', 'BL', 'DL', 'BR', 'DR',
    'LCGL', 'RCGL', 'UCGL', 'UCGR', 'PL', 'PR', 'PV', 'WL', 'WR', 'CPL', 'CPR', 'SL', 'SR'];
  var DYN_AKEYS = ['thBody', 'thLowerL', 'thLowerR', 'thUpperL', 'thUpperR', 'thKnuckleL', 'thKnuckleR', 'thBeam'];

  function dynSnapshot(q, refAngles) {
    var beta = q.length > 2 ? q[2] : 0;
    var k = kinLayout(q[0] * 1000, q[1], beta);   // q 的 ty 用 m，内部几何用 mm
    if (!k) return null;
    var v = [], idx = {};
    DYN_PKEYS.forEach(function (key) {
      idx[key] = v.length;
      v.push(k[key].x / 1000, k[key].y / 1000);
    });
    DYN_AKEYS.forEach(function (key) {
      idx[key] = v.length;
      var a = k[key];
      /* 上/下臂角可能落在 ±π 两侧；以基准位形为参考展开，避免 atan2 分支跳变。 */
      if (refAngles && typeof refAngles[key] === 'number') {
        a += 2 * Math.PI * Math.round((refAngles[key] - a) / (2 * Math.PI));
      }
      v.push(a);
    });
    return { k: k, v: v, idx: idx };
  }

  /* 向量值的中心差分：返回 f0、∂f/∂q、∂²f/∂q∂q */
  function tryNumDeriv(q0, h, fn) {
    var n = q0.length, i, j, k, qp, qm, a, b;
    var f0 = fn(q0);
    if (!f0) return null;
    var N = f0.length;
    var fp = new Array(n), fm = new Array(n);
    var g = new Array(n), H = new Array(n);
    for (i = 0; i < n; i++) {
      qp = q0.slice(); qp[i] += h[i];
      qm = q0.slice(); qm[i] -= h[i];
      a = fn(qp); b = fn(qm);
      if (!a || !b) return null;
      fp[i] = a; fm[i] = b;
      g[i] = new Array(N);
      H[i] = new Array(n);
      for (j = 0; j < n; j++) H[i][j] = new Array(N);
      for (k = 0; k < N; k++) g[i][k] = (a[k] - b[k]) / (2 * h[i]);
    }
    for (i = 0; i < n; i++) {
      for (k = 0; k < N; k++) H[i][i][k] = (fp[i][k] - 2 * f0[k] + fm[i][k]) / (h[i] * h[i]);
      for (j = i + 1; j < n; j++) {
        var qpp = q0.slice(); qpp[i] += h[i]; qpp[j] += h[j];
        var qpm = q0.slice(); qpm[i] += h[i]; qpm[j] -= h[j];
        var qmp = q0.slice(); qmp[i] -= h[i]; qmp[j] += h[j];
        var qmm = q0.slice(); qmm[i] -= h[i]; qmm[j] -= h[j];
        a = fn(qpp); b = fn(qpm); var cc = fn(qmp); var d = fn(qmm);
        if (!a || !b || !cc || !d) return null;
        for (k = 0; k < N; k++) {
          var val = (a[k] - b[k] - cc[k] + d[k]) / (4 * h[i] * h[j]);
          H[i][j][k] = val;
          H[j][i][k] = val;
        }
      }
    }
    return { f0: f0, g: g, H: H, h: h };
  }

  function numDerivRetry(q0, h0, fn) {
    for (var attempt = 0; attempt < 4; attempt++) {
      var sc = Math.pow(0.5, attempt);
      var h = h0.map(function (v) { return v * sc; });
      var r = tryNumDeriv(q0, h, fn);
      if (r) return r;
    }
    return null;
  }

  function solveLinear(M, b) {
    var n = b.length;
    var A = M.map(function (row, i) { return row.slice().concat([b[i]]); });
    for (var col = 0; col < n; col++) {
      var piv = col;
      for (var r = col + 1; r < n; r++) if (Math.abs(A[r][col]) > Math.abs(A[piv][col])) piv = r;
      if (Math.abs(A[piv][col]) < 1e-12) return null;
      if (piv !== col) { var tmp = A[piv]; A[piv] = A[col]; A[col] = tmp; }
      var pv = A[col][col];
      for (var rr = col; rr <= n; rr++) A[col][rr] /= pv;
      for (var r2 = 0; r2 < n; r2++) {
        if (r2 === col) continue;
        var f = A[r2][col];
        if (!f) continue;
        for (var c2 = col; c2 <= n; c2++) A[r2][c2] -= f * A[col][c2];
      }
    }
    return A.map(function (row) { return row[n]; });
  }

  function computeDynamics(lay, vf, qdIn) {
    var p = state.params;
    var mm = massModel();
    /* 无质量平衡梁：β 没有惯性，不能作为独立动力学自由度；
     * 取静力平衡角（layout 已给出）并固定，避免质量矩阵奇异。 */
    var beamDof = !state.beamLocked && mm.mb > 1e-9;
    var n = beamDof ? 3 : 2;
    var q0 = [lay.ty / 1000, lay.phi, lay.beam.beta];
    if (n === 2) q0 = q0.slice(0, 2);
    var qd = (qdIn ? qdIn.slice(0, n) : [0, (p.rollRate0 || 0) * DEG, 0].slice(0, n));
    var G = Core.G;                          // m/s²

    var h0 = [0.00025, 0.0020, 0.0020].slice(0, n);
    var snapBase = dynSnapshot(q0);
    var der = numDerivRetry(q0, h0, function (q) {
      var s = dynSnapshot(q, snapBase ? snapBase.k : null);
      return s ? s.v : null;
    });
    if (!der) {
      return {
        failed: true, q: q0, qd: qd, qdd: q0.map(function () { return 0; }),
        omega: qd[1], alpha: 0, I: mm.Is, mass: mm, pts: {}, links: {},
        M: [], Q: [], c: [], balanced: vf.balanced, note: '超出机构可达范围'
      };
    }

    var snap0 = snapBase || dynSnapshot(q0);
    var idx = snap0.idx;
    var N = der.f0.length;
    var g = der.g, H = der.H;
    var jp = function (key, i) { var o = idx[key]; return { x: g[i][o], y: g[i][o + 1] }; };
    var hp = function (key, i, j) { var o = idx[key]; return { x: H[i][j][o], y: H[i][j][o + 1] }; };
    var ga = function (key, i) { return g[i][idx[key]]; };
    var Ha = function (key, i, j) { return H[i][j][idx[key]]; };

    var elems = [
      { label: '簧上质量', m: mm.ms, I: mm.Is, pt: 'cg', ang: 'thBody' },
      { label: '平衡梁', m: mm.mb, I: mm.Ib, pt: 'PV', ang: 'thBeam' },
      { label: '左轮边', m: mm.mu, I: mm.Iu, pt: 'WL', ang: 'thKnuckleL' },
      { label: '右轮边', m: mm.mu, I: mm.Iu, pt: 'WR', ang: 'thKnuckleR' },
      { label: '左下 A 臂', m: mm.ma, I: mm.Ia1, pt: 'LCGL', ang: 'thLowerL' },
      { label: '右下 A 臂', m: mm.ma, I: mm.Ia1, pt: 'RCGL', ang: 'thLowerR' },
      { label: '左上 A 臂', m: mm.ma, I: mm.Ia2, pt: 'UCGL', ang: 'thUpperL' },
      { label: '右上 A 臂', m: mm.ma, I: mm.Ia2, pt: 'UCGR', ang: 'thUpperR' }
    ];

    /* 整车质量加权重心：位置/J/H 都是各构件的质量加权平均 */
    var totalMass = 0;
    elems.forEach(function (e) { totalMass += Math.max(0, e.m); });
    totalMass = Math.max(totalMass, 1e-9);
    var cgAllJ = [], cgAllH = [];
    for (i = 0; i < n; i++) cgAllJ.push({ x: 0, y: 0 });
    for (i = 0; i < n; i++) {
      cgAllH.push([]);
      for (j = 0; j < n; j++) cgAllH[i].push({ x: 0, y: 0 });
    }
    elems.forEach(function (e) {
      if (!(e.m > 0)) return;
      for (i = 0; i < n; i++) {
        var Je = jp(e.pt, i);
        cgAllJ[i].x += e.m * Je.x; cgAllJ[i].y += e.m * Je.y;
      }
      for (i = 0; i < n; i++) for (j = 0; j < n; j++) {
        var He = hp(e.pt, i, j);
        cgAllH[i][j].x += e.m * He.x; cgAllH[i][j].y += e.m * He.y;
      }
    });
    for (i = 0; i < n; i++) { cgAllJ[i].x /= totalMass; cgAllJ[i].y /= totalMass; }
    for (i = 0; i < n; i++) for (j = 0; j < n; j++) { cgAllH[i][j].x /= totalMass; cgAllH[i][j].y /= totalMass; }
    var cgAllPos = { x: 0, y: 0 };
    elems.forEach(function (e) {
      if (!(e.m > 0)) return;
      cgAllPos.x += e.m * snap0.k[e.pt].x; cgAllPos.y += e.m * snap0.k[e.pt].y;
    });
    cgAllPos.x /= totalMass; cgAllPos.y /= totalMass;

    var qdqd = 0;
    var M = [], c = [], Q = [], Qg = [], Ql = [], Qs = [], Qc = [];
    var i, j;
    for (i = 0; i < n; i++) {
      M.push(new Array(n)); c.push(0); Q.push(0); Qg.push(0); Ql.push(0); Qs.push(0); Qc.push(0);
    }
    for (i = 0; i < n; i++) for (j = 0; j < n; j++) M[i][j] = 0;

    var FyL = lay.left.FyGround || 0, FyR = lay.right.FyGround || 0;
    var ay = p.ay || 0;

    elems.forEach(function (e) {
      if (!(e.m > 0)) return;
      var J = [], thg = [];
      for (i = 0; i < n; i++) { J.push(jp(e.pt, i)); thg.push(ga(e.ang, i)); }
      for (i = 0; i < n; i++) for (j = 0; j < n; j++) {
        M[i][j] += e.m * (J[i].x * J[j].x + J[i].y * J[j].y) + e.I * thg[i] * thg[j];
      }
      var hqq = { x: 0, y: 0 };
      for (i = 0; i < n; i++) for (j = 0; j < n; j++) {
        var hh = hp(e.pt, i, j);
        var w = qd[i] * qd[j];
        hqq.x += hh.x * w; hqq.y += hh.y * w;
      }
      var thqq = 0;
      for (i = 0; i < n; i++) for (j = 0; j < n; j++) thqq += Ha(e.ang, i, j) * qd[i] * qd[j];
      for (i = 0; i < n; i++) {
        c[i] += e.m * (J[i].x * hqq.x + J[i].y * hqq.y) + e.I * thg[i] * thqq;
        var Fx = e.m * ay * G, Fy = -e.m * G;
        Qg[i] += Fy * J[i].y;
        Ql[i] += Fx * J[i].x;
        Q[i] += Fx * J[i].x + Fy * J[i].y;
      }
    });

    /* 地面侧向力（准静态冻结；垂向反力在 CP_y 约束下不做虚功） */
    for (i = 0; i < n; i++) {
      var qc = FyL * jp('CPL', i).x + FyR * jp('CPR', i).x;
      Qc[i] += qc; Q[i] += qc;
    }

    /* 弹簧 + 阻尼广义力（长度单位 m；弹簧刚度 N/mm 换算为 N/m） */
    var uL = { x: (snap0.k.PL.x - snap0.k.SL.x) / snap0.k.springL, y: (snap0.k.PL.y - snap0.k.SL.y) / snap0.k.springL };
    var uR = { x: (snap0.k.PR.x - snap0.k.SR.x) / snap0.k.springR, y: (snap0.k.PR.y - snap0.k.SR.y) / snap0.k.springR };
    var vTopL = { x: 0, y: 0 }, vBotL = { x: 0, y: 0 }, vTopR = { x: 0, y: 0 }, vBotR = { x: 0, y: 0 };
    for (i = 0; i < n; i++) {
      var jtL = jp('PL', i), jbL = jp('SL', i), jtR = jp('PR', i), jbR = jp('SR', i);
      vTopL.x += jtL.x * qd[i]; vTopL.y += jtL.y * qd[i];
      vBotL.x += jbL.x * qd[i]; vBotL.y += jbL.y * qd[i];
      vTopR.x += jtR.x * qd[i]; vTopR.y += jtR.y * qd[i];
      vBotR.x += jbR.x * qd[i]; vBotR.y += jbR.y * qd[i];
    }
    var LdL = uL.x * (vTopL.x - vBotL.x) + uL.y * (vTopL.y - vBotL.y);
    var LdR = uR.x * (vTopR.x - vBotR.x) + uR.y * (vTopR.y - vBotR.y);
    var FsL = Math.max(0, p.springRate * (state.springFree - snap0.k.springL));
    var FsR = Math.max(0, p.springRate * (state.springFree - snap0.k.springR));
    var cSI = (p.damping || 0) * 1000;        // N·s/mm -> N·s/m
    var FdL = -cSI * LdL;
    var FdR = -cSI * LdR;
    for (i = 0; i < n; i++) {
      var dL = jp('PL', i).x * uL.x + jp('PL', i).y * uL.y - (jp('SL', i).x * uL.x + jp('SL', i).y * uL.y);
      var dR = jp('PR', i).x * uR.x + jp('PR', i).y * uR.y - (jp('SR', i).x * uR.x + jp('SR', i).y * uR.y);
      var qq = (FsL + FdL) * dL + (FsR + FdR) * dR;
      Qs[i] += qq; Q[i] += qq;
    }

    var rhs = [];
    for (i = 0; i < n; i++) rhs.push(Q[i] - c[i]);
    var qdd = null, constraintTy = 0;
    if (state.dynConstrainHeave !== false && n > 1) {
      /* 升沉按静力平衡约束（与静态位形一致）；只解 φ（及 β）自由度。
       * 升沉方程残差作为约束反力输出，不再表现为虚假的垂向加速度。 */
      var nr = n - 1, Mr = [], br = [];
      for (i = 0; i < nr; i++) {
        Mr.push([]);
        for (j = 0; j < nr; j++) Mr[i].push(M[i + 1][j + 1]);
        br.push(rhs[i + 1]);
      }
      var qr = solveLinear(Mr, br);
      if (qr) {
        qdd = [0].concat(qr);
        constraintTy = rhs[0];
        for (j = 0; j < n; j++) constraintTy -= M[0][j] * qdd[j];
      }
    } else {
      qdd = solveLinear(M, rhs);
    }
    if (!qdd) {
      return {
        failed: true, q: q0, qd: qd, qdd: q0.map(function () { return 0; }),
        omega: qd[1], alpha: 0, I: mm.Is, mass: mm, pts: {}, links: {},
        M: M, Q: Q, c: c, balanced: vf.balanced, note: '质量矩阵奇异'
      };
    }

    /* 关键点速度/加速度：a = J q̈ + H:(q̇q̇) */
    var pts = {};
    DYN_PKEYS.forEach(function (key) {
      var vx = 0, vy = 0, ax = 0, ay2 = 0;
      for (i = 0; i < n; i++) {
        var J = jp(key, i);
        vx += J.x * qd[i]; vy += J.y * qd[i];
        ax += J.x * qdd[i]; ay2 += J.y * qdd[i];
        for (j = 0; j < n; j++) {
          var Hp = hp(key, i, j);
          ax += Hp.x * qd[i] * qd[j]; ay2 += Hp.y * qd[i] * qd[j];
        }
      }
      var P = snap0.k[key];
      pts[key] = {
        x: P.x, y: P.y, vx: vx * 1000, vy: vy * 1000, v: Math.hypot(vx, vy) * 1000,
        ax: ax * 1000, ay: ay2 * 1000, a: Math.hypot(ax, ay2) * 1000
      };
    });

    (function () {
      var vx = 0, vy = 0, ax = 0, ay2 = 0;
      for (var ii = 0; ii < n; ii++) {
        vx += cgAllJ[ii].x * qd[ii]; vy += cgAllJ[ii].y * qd[ii];
        ax += cgAllJ[ii].x * qdd[ii]; ay2 += cgAllJ[ii].y * qdd[ii];
        for (var jj = 0; jj < n; jj++) {
          ax += cgAllH[ii][jj].x * qd[ii] * qd[jj];
          ay2 += cgAllH[ii][jj].y * qd[ii] * qd[jj];
        }
      }
      pts.cgAll = {
        x: cgAllPos.x, y: cgAllPos.y, vx: vx * 1000, vy: vy * 1000, v: Math.hypot(vx, vy) * 1000,
        ax: ax * 1000, ay: ay2 * 1000, a: Math.hypot(ax, ay2) * 1000
      };
    })();

    var angles = {};
    DYN_AKEYS.forEach(function (key) {
      var w = 0, al = 0;
      for (i = 0; i < n; i++) {
        w += ga(key, i) * qd[i];
        al += ga(key, i) * qdd[i];
        for (j = 0; j < n; j++) al += Ha(key, i, j) * qd[i] * qd[j];
      }
      angles[key] = { w: w, al: al };
    });

    /* 能量（J） */
    var T = 0;
    for (i = 0; i < n; i++) for (j = 0; j < n; j++) T += 0.5 * qd[i] * M[i][j] * qd[j];
    var V = 0;
    elems.forEach(function (e) { if (e.m > 0) V += e.m * G * (snap0.k[e.pt].y / 1000); });
    var dLsL = Math.max(0, state.springFree - snap0.k.springL) / 1000;
    var dLsR = Math.max(0, state.springFree - snap0.k.springR) / 1000;
    V += 0.5 * (p.springRate * 1000) * dLsL * dLsL;
    V += 0.5 * (p.springRate * 1000) * dLsR * dLsR;

    return {
      failed: false,
      q: q0, qd: qd, qdd: qdd,
      omega: qd[1], alpha: qdd[1], I: mm.Is,
      constrainHeave: state.dynConstrainHeave !== false, constraintTy: constraintTy,
      M: M, Q: Q, c: c,
      Qg: Qg, Ql: Ql, Qs: Qs, Qc: Qc,
      mass: mm, balanced: vf.balanced,
      energy: { T: T, V: V, E: T + V },
      pts: pts, angles: angles,
      links: {
        body: angles.thBody,
        lowerL: angles.thLowerL, lowerR: angles.thLowerR,
        upperL: angles.thUpperL, upperR: angles.thUpperR,
        knuckleL: angles.thKnuckleL, knuckleR: angles.thKnuckleR,
        beam: angles.thBeam
      },
      body: angles.thBody,
      spring: { L: snap0.k.springL, R: snap0.k.springR, FsL: FsL, FsR: FsR, FdL: FdL, FdR: FdR, LdL: LdL, LdR: LdR },
      h: der.h
    };
  }

  function analyzeVehicle(lay) {
    if (!lay) return null;
    var vf = vehicleForceBalance(lay);
    var dyn = computeDynamics(lay, vf);
    return { forces: vf, dyn: dyn };
  }

  /* 整车外部力：重力 + 侧向惯性力 + 左右接地点反力
   * 力矩以逆时针为正，力臂单位 mm，输出力矩 N·m。 */
  function vehicleForceBalance(lay) {
    var p = state.params;
    var cg = lay.tr({ x: 0, y: p.hcg });
    var cpl = lay.left.CP, cpr = lay.right.CP;
    var W = 2 * state.Fz;
    var Flat = 2 * state.Fz * (p.ay || 0);
    var FL = { x: lay.left.FyGround || 0, y: lay.left.FzGround || 0 };
    var FR = { x: lay.right.FyGround || 0, y: lay.right.FzGround || 0 };
    var Wv = { x: 0, y: -W };
    var Fv = { x: Flat, y: 0 };

    var sumFx = FL.x + FR.x + Fv.x;
    var sumFz = FL.y + FR.y + Wv.y;
    var mCG = cross(sub(cpl, cg), FL) + cross(sub(cpr, cg), FR);
    var mCPL = cross(sub(cg, cpl), add(Wv, Fv)) + cross(sub(cpr, cpl), FR);
    var mCPR = cross(sub(cg, cpr), add(Wv, Fv)) + cross(sub(cpl, cpr), FL);
    var mWL = cross(sub(cpl, lay.left.W), FL);
    var mWR = cross(sub(cpr, lay.right.W), FR);
    var mCG_Nm = mCG / 1000, mCPL_Nm = mCPL / 1000, mCPR_Nm = mCPR / 1000;
    var balanced = Math.abs(sumFx) < BAL_TOL_F && Math.abs(sumFz) < BAL_TOL_F && Math.abs(mCG_Nm) < BAL_TOL_M;

    return {
      cg: cg, cpl: cpl, cpr: cpr,
      W: W, Flat: Flat, FL: FL, FR: FR, Wv: Wv, Fv: Fv,
      sumFx: sumFx, sumFz: sumFz,
      mCG: mCG_Nm, mCPL: mCPL_Nm, mCPR: mCPR_Nm,
      mWL: mWL / 1000, mWR: mWR / 1000,
      /* 地面纯力矩是自由矢量：绕两接地点写矩平衡时，M_cpL + M_cpR 才是可定值。
       * 这里给出总需求，以及“左右均分”的显示值，避免把同一个总力矩重复计两次。 */
      mcpTotalReq: -mCPL_Nm,
      mcpLReq: -mCPL_Nm / 2, mcpRReq: -mCPR_Nm / 2,
      muL: FL.y > 1 ? Math.abs(FL.x) / FL.y : 0,
      muR: FR.y > 1 ? Math.abs(FR.x) / FR.y : 0,
      balanced: balanced
    };
  }

  function ghostSides() {
    var p = state.params, sp = state.model.staticPose;
    var ty0 = -sp.CP.y;
    var T = function (pt) { return { x: pt.x, y: pt.y + ty0 }; };
    var mk = function (mirror) {
      var bm = mirror ? -1 : 1;
      var P = function (pt) { return T({ x: bm * pt.x, y: pt.y }); };
      var gamma = mirror ? -sp.gamma : sp.gamma;
      return {
        mirror: mirror,
        A: P(p.A), B: P(p.B), C: P(sp.C), D: P(sp.D),
        W: P(sp.W), CP: P(sp.CP), S: P(sp.S), P: P(p.springTop),
        u: { x: bm * sp.u.x, y: sp.u.y },
        gamma: gamma,
        v: { x: Math.sin(gamma), y: Math.cos(gamma) },
        R: p.R, tireW: p.tireW, dW: p.dW
      };
    };
    return { left: mk(true), right: mk(false) };
  }

  /* ------------------------------------------------------------------ */
  /* 画布工具                                                            */
  /* ------------------------------------------------------------------ */

  function fitCanvas(cv) {
    var rect = cv.getBoundingClientRect();
    var dpr = Math.min(window.devicePixelRatio || 1, 2);
    var w = Math.max(1, Math.round(rect.width));
    var h = Math.max(1, Math.round(rect.height));
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
      cv.width = Math.round(w * dpr);
      cv.height = Math.round(h * dpr);
    }
    var ctx = cv.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { w: w, h: h, ctx: ctx };
  }

  function roundRect(ctx, x, y, w, h, r) {
    r = Math.min(r, w / 2, h / 2);
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }

  function tag(ctx, text, x, y, color, align) {
    ctx.font = '11px ' + MONO;
    var padX = 5;
    var tw = ctx.measureText(text).width;
    var w = tw + padX * 2;
    var h = 18;
    var tx = align === 'right' ? x - w : align === 'center' ? x - w / 2 : x;
    ctx.fillStyle = 'rgba(6,12,22,0.84)';
    roundRect(ctx, tx, y - h / 2, w, h, 4);
    ctx.fill();
    ctx.strokeStyle = 'rgba(120,160,220,0.13)';
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = color;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, tx + padX, y + 0.5);
  }

  var labelBoxes = [];
  function resetLabelBoxes() { labelBoxes = []; }

  function drawLabel(ctx, text, ax, ay, color, prefer, bounds) {
    ctx.font = '11px ' + MONO;
    var tw = ctx.measureText(text).width + 10;
    var h = 18;
    var dirs = (prefer && prefer.length) ? prefer : ['right', 'left', 'up', 'down'];
    var cands = [];
    dirs.forEach(function (d) {
      if (d === 'right') cands.push({ x: 10, y: 0, align: 'left' });
      else if (d === 'left') cands.push({ x: -10, y: 0, align: 'right' });
      else if (d === 'up') cands.push({ x: 0, y: -19, align: 'center' });
      else cands.push({ x: 0, y: 19, align: 'center' });
    });
    cands = cands.concat([
      { x: 12, y: -22, align: 'left' }, { x: 12, y: 22, align: 'left' },
      { x: -12, y: -22, align: 'right' }, { x: -12, y: 22, align: 'right' },
      { x: 0, y: -40, align: 'center' }, { x: 0, y: 40, align: 'center' }
    ]);
    var pick = null;
    for (var i = 0; i < cands.length; i++) {
      var cd = cands[i];
      var cx = ax + cd.x, cy = ay + cd.y, align = cd.align;
      var tx = align === 'right' ? cx - tw : align === 'center' ? cx - tw / 2 : cx;
      var r = { x: tx, y: cy - h / 2, w: tw, h: h };
      var inside = !bounds || (r.x >= 2 && r.y >= 2 && r.x + r.w <= bounds.w - 2 && r.y + r.h <= bounds.h - 2);
      var hit = false;
      for (var k = 0; k < labelBoxes.length; k++) {
        var b = labelBoxes[k];
        if (r.x < b.x + b.w + 3 && r.x + r.w + 3 > b.x && r.y < b.y + b.h + 3 && r.y + r.h + 3 > b.y) { hit = true; break; }
      }
      if (inside && !hit) { pick = { cx: cx, cy: cy, align: align, r: r }; break; }
      if (!pick) pick = { cx: cx, cy: cy, align: align, r: r };
    }
    if (!pick) return;
    if (bounds) {
      var dx = 0, dy = 0;
      if (pick.r.x < 2) dx = 2 - pick.r.x;
      else if (pick.r.x + pick.r.w > bounds.w - 2) dx = bounds.w - 2 - (pick.r.x + pick.r.w);
      if (pick.r.y < 2) dy = 2 - pick.r.y;
      else if (pick.r.y + pick.r.h > bounds.h - 2) dy = bounds.h - 2 - (pick.r.y + pick.r.h);
      pick.cx += dx; pick.cy += dy;
      pick.r.x += dx; pick.r.y += dy;
    }
    labelBoxes.push(pick.r);
    tag(ctx, text, pick.cx, pick.cy, color, pick.align);
  }

  function joint(ctx, x, y, color, r) {
    ctx.beginPath();
    ctx.arc(x, y, r || 4.6, 0, Math.PI * 2);
    ctx.fillStyle = COL.jointFill;
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.9;
    ctx.stroke();
  }

  function arrow(ctx, x1, y1, x2, y2, color, lw) {
    var ang = Math.atan2(y2 - y1, x2 - x1);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = lw;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2 - Math.cos(ang) * 8, y2 - Math.sin(ang) * 8);
    ctx.stroke();
    var hl = 11;
    ctx.beginPath();
    ctx.moveTo(x2, y2);
    ctx.lineTo(x2 - Math.cos(ang - 0.4) * hl, y2 - Math.sin(ang - 0.4) * hl);
    ctx.lineTo(x2 - Math.cos(ang + 0.4) * hl, y2 - Math.sin(ang + 0.4) * hl);
    ctx.closePath();
    ctx.fill();
  }

  /* ------------------------------------------------------------------ */
  /* 主场景                                                              */
  /* ------------------------------------------------------------------ */

  function renderScene() {
    var f = fitCanvas($('scene'));
    var ctx = f.ctx, w = f.w, h = f.h;

    var bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, '#0b1627');
    bg.addColorStop(1, '#080f1c');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    var glow = ctx.createRadialGradient(w * 0.5, h * 0.5, 40, w * 0.5, h * 0.5, Math.max(w, h) * 0.7);
    glow.addColorStop(0, 'rgba(60,130,220,0.10)');
    glow.addColorStop(1, 'rgba(60,130,220,0)');
    ctx.fillStyle = glow;
    ctx.fillRect(0, 0, w, h);

    var errEl = $('err');
    var m = state.model;
    if (!m || !m.ok || !state.layout) {
      errEl.hidden = false;
      errEl.textContent = state.error || '模型尚未建立';
      return;
    }
    errEl.hidden = true;
    errEl.textContent = '';
    resetLabelBoxes();

    var p = state.params, lay = state.layout;
    var bounds = {
      x0: -Math.max(m.staticPose.W.x + p.tireW / 2 + 120, p.springTop.x + 270, 980),
      y0: -165,
      x1: Math.max(m.staticPose.W.x + p.tireW / 2 + 120, p.springTop.x + 270, 980),
      y1: Math.max(p.springTop.y + 80, m.staticPose.W.y + p.R + 55, 700)
    };

    var pad = { l: 20, r: 20, t: 18, b: 22 };
    var availW = Math.max(10, w - pad.l - pad.r);
    var availH = Math.max(10, h - pad.t - pad.b);
    var worldW = bounds.x1 - bounds.x0;
    var worldH = bounds.y1 - bounds.y0;
    var scale = Math.min(availW / worldW, availH / worldH);
    var ox = pad.l + (availW - worldW * scale) / 2 - bounds.x0 * scale;
    var oy = pad.t + (availH - worldH * scale) / 2 + bounds.y1 * scale;
    var X = function (x) { return ox + x * scale; };
    var Y = function (y) { return oy - y * scale; };
    var view = { X: X, Y: Y, scale: scale, pad: pad, w: w, h: h };

    /* 网格 */
    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.l, pad.t, availW, availH);
    ctx.clip();
    var gx0 = Math.floor(bounds.x0 / 50) * 50;
    var gy0 = Math.floor(bounds.y0 / 50) * 50;
    for (var gx = gx0; gx <= bounds.x1; gx += 50) {
      ctx.beginPath();
      ctx.strokeStyle = (gx % 100 === 0) ? COL.gridMajor : COL.gridMinor;
      ctx.lineWidth = 1;
      ctx.moveTo(X(gx) + 0.5, pad.t);
      ctx.lineTo(X(gx) + 0.5, h - pad.b);
      ctx.stroke();
    }
    for (var gy = gy0; gy <= bounds.y1; gy += 50) {
      ctx.beginPath();
      ctx.strokeStyle = (gy % 100 === 0) ? COL.gridMajor : COL.gridMinor;
      ctx.lineWidth = 1;
      ctx.moveTo(pad.l, Y(gy) + 0.5);
      ctx.lineTo(w - pad.r, Y(gy) + 0.5);
      ctx.stroke();
    }
    ctx.restore();

    /* 地面（固定参考系） */
    ctx.strokeStyle = COL.ground;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.moveTo(X(bounds.x0), Y(0));
    ctx.lineTo(X(bounds.x1), Y(0));
    ctx.stroke();
    ctx.strokeStyle = 'rgba(58,84,120,0.55)';
    ctx.lineWidth = 1;
    for (var hx = Math.floor(bounds.x0 / 42) * 42; hx < bounds.x1; hx += 42) {
      ctx.beginPath();
      ctx.moveTo(X(hx), Y(0) + 1);
      ctx.lineTo(X(hx) - 9, Y(0) + 10);
      ctx.stroke();
    }
    ctx.font = '9.5px ' + MONO;
    ctx.fillStyle = 'rgba(150,170,196,0.95)';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'bottom';
    ctx.fillText('地面基准 y = 0（固定）', X(bounds.x0) + 6, Y(0) + 26);

    /* 中心线 */
    ctx.save();
    ctx.setLineDash([7, 7]);
    ctx.strokeStyle = 'rgba(125,144,171,0.35)';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(X(0), pad.t);
    ctx.lineTo(X(0), h - pad.b);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();

    /* 静态虚影 */
    if (state.show.ghost && (Math.abs(state.travelL) > 0.4 || Math.abs(state.travelR) > 0.4)) {
      var gs = ghostSides();
      drawSuspensionSide(ctx, gs.left, view, { ghost: true, color: 'rgba(200,220,255,0.15)', width: 4 });
      drawSuspensionSide(ctx, gs.right, view, { ghost: true, color: 'rgba(200,220,255,0.15)', width: 4 });
    }

    /* 车身 */
    drawBody(ctx, view, lay);

    /* 平衡梁 */
    drawBeam(ctx, view, lay);

    /* 瞬心 / 侧倾中心（右侧） */
    if (state.show.ic) drawICRC(ctx, view, lay);

    /* 左右机构 */
    drawSuspensionSide(ctx, lay.left, view, { color: COL.link, width: 5.5, tire: true, joints: true, spring: true });
    drawSuspensionSide(ctx, lay.right, view, { color: COL.link, width: 5.5, tire: true, joints: true, spring: true });

    /* 力矢量：左轮带数值，右轮只画箭头 */
    if (state.show.forces) {
      view.forceMax = forceMaxOf(lay);
      drawForceArrows(ctx, lay.left, view, false);
      drawForceArrows(ctx, lay.right, view, false);
    }

    /* 标注 */
    if (state.show.labels) {
      drawAnnotations(ctx, view, lay);
      drawCG(ctx, view, lay);
    }
    if (state.show.levers) drawLeverArms(ctx, view, lay);

    /* 地面线绘制在最上层，确保轮胎与地面接触关系清晰 */
    ctx.strokeStyle = 'rgba(58,84,120,0.95)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(X(bounds.x0), Y(0));
    ctx.lineTo(X(bounds.x1), Y(0));
    ctx.stroke();

    drawScaleBar(ctx, view);
  }

  function forceMaxOf(lay) {
    var mx = Math.max(Math.abs(state.Fz), Math.abs(wheelFy()), 1);
    [lay.left, lay.right].forEach(function (s) {
      if (s.FzGround) mx = Math.max(mx, Math.abs(s.FzGround));
      if (s.FyGround) mx = Math.max(mx, Math.abs(s.FyGround));
      if (!s.f) return;
      mx = Math.max(mx, s.f.magSpring, s.f.magLower, s.f.magRA, s.f.magUpper);
    });
    return mx;
  }

  function drawBody(ctx, view, lay) {
    var p = state.params;
    var tr = lay.tr, X = view.X, Y = view.Y;
    var poly = function (pts, fill, stroke) {
      ctx.beginPath();
      pts.forEach(function (pt, i) {
        var q = tr(pt);
        if (i) ctx.lineTo(X(q.x), Y(q.y));
        else ctx.moveTo(X(q.x), Y(q.y));
      });
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.fill();
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 1.3;
      ctx.stroke();
    };

    /* 车身底板（横跨中心线） */
    poly([
      { x: -p.A.x - 14, y: p.A.y - 64 },
      { x: p.A.x + 14, y: p.A.y - 64 },
      { x: p.A.x + 14, y: p.A.y - 14 },
      { x: -p.A.x - 14, y: p.A.y - 14 }
    ], 'rgba(120,155,200,0.08)', 'rgba(130,165,210,0.40)');

    /* 中央通道 */
    poly([
      { x: -80, y: p.A.y - 14 },
      { x: 80, y: p.A.y - 14 },
      { x: 60, y: p.A.y + 12 },
      { x: -60, y: p.A.y + 12 }
    ], 'rgba(120,155,200,0.05)', 'rgba(130,165,210,0.22)');

    /* 左右减振塔 */
    [1, -1].forEach(function (m) {
      poly([
        { x: m * (p.springTop.x - 92), y: p.springTop.y + 34 },
        { x: m * (p.springTop.x + 58), y: p.springTop.y + 34 },
        { x: m * (p.B.x + 26), y: p.B.y - 6 },
        { x: m * (p.B.x - 110), y: p.B.y - 6 }
      ], 'rgba(120,155,200,0.07)', 'rgba(130,165,210,0.34)');
    });
  }

  function drawBeam(ctx, view, lay) {
    var p = state.params, tr = lay.tr, X = view.X, Y = view.Y;
    var b = lay.beam;
    var PL = tr(b.PL), PR = tr(b.PR), PV = tr(b.pivot);
    var BL = tr({ x: -72, y: p.A.y - 18 }), BR = tr({ x: 72, y: p.A.y - 18 });

    /* 中央支座 */
    ctx.beginPath();
    ctx.moveTo(X(BL.x), Y(BL.y));
    ctx.lineTo(X(PV.x), Y(PV.y));
    ctx.lineTo(X(BR.x), Y(BR.y));
    ctx.closePath();
    ctx.fillStyle = 'rgba(120,155,200,0.07)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(130,165,210,0.34)';
    ctx.lineWidth = 1.2;
    ctx.stroke();

    /* 横梁 */
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(X(PL.x), Y(PL.y));
    ctx.lineTo(X(PR.x), Y(PR.y));
    ctx.strokeStyle = 'rgba(8,15,27,0.9)';
    ctx.lineWidth = 12;
    ctx.stroke();
    ctx.strokeStyle = state.beamLocked ? '#b8c9dd' : '#9fc3e0';
    ctx.lineWidth = 6.5;
    ctx.stroke();
    ctx.strokeStyle = 'rgba(255,255,255,0.25)';
    ctx.lineWidth = 1.4;
    ctx.stroke();

    /* 端部销 */
    [PL, PR].forEach(function (q) {
      ctx.beginPath();
      ctx.arc(X(q.x), Y(q.y), 5.2, 0, Math.PI * 2);
      ctx.fillStyle = '#142238';
      ctx.fill();
      ctx.strokeStyle = '#cfe0f2';
      ctx.lineWidth = 1.6;
      ctx.stroke();
    });

    /* 枢轴 + 锁止标记 */
    ctx.beginPath();
    ctx.arc(X(PV.x), Y(PV.y), 6.5, 0, Math.PI * 2);
    ctx.fillStyle = '#142238';
    ctx.fill();
    ctx.strokeStyle = state.beamLocked ? '#ffd166' : '#7ee0ff';
    ctx.lineWidth = 2;
    ctx.stroke();
    if (state.beamLocked) {
      ctx.save();
      ctx.translate(X(PV.x), Y(PV.y));
      ctx.strokeStyle = 'rgba(255,209,102,0.9)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(-4, -4); ctx.lineTo(4, 4);
      ctx.moveTo(4, -4); ctx.lineTo(-4, 4);
      ctx.stroke();
      ctx.restore();
    }

    drawLabel(ctx,
      state.beamLocked ? '平衡梁 · 锁止' : '平衡梁 · 自由 β ' + (b.beta / DEG).toFixed(2) + '°',
      X(PV.x), Y(PV.y), state.beamLocked ? '#ffd166' : '#7ee0ff',
      ['up', 'left', 'right'], { w: view.w, h: view.h });
    drawLabel(ctx, 'ΣM ' + (b.Msum / 1000).toFixed(2) + ' kN·m',
      X(PV.x) + 74, Y(PV.y) + 4, '#ffd166', ['right', 'left', 'down'], { w: view.w, h: view.h });
    drawLabel(ctx, 'M_L ' + (b.ML / 1000).toFixed(2) + ' kN·m',
      X(PL.x), Y(PL.y) - 16, '#ffd166', ['up', 'left', 'right'], { w: view.w, h: view.h });
    drawLabel(ctx, 'M_R ' + (b.MR / 1000).toFixed(2) + ' kN·m',
      X(PR.x), Y(PR.y) - 16, '#ffd166', ['up', 'left', 'right'], { w: view.w, h: view.h });
  }

  function drawICRC(ctx, view, lay) {
    var s = lay.right;
    ctx.save();
    ctx.beginPath();
    ctx.rect(view.pad.l, view.pad.t, view.w - view.pad.l - view.pad.r, view.h - view.pad.t - view.pad.b);
    ctx.clip();
    ctx.setLineDash([5, 5]);
    ctx.strokeStyle = COL.ic;
    ctx.lineWidth = 1.1;
    var extend = function (a, b) {
      var ax = view.X(a.x), ay = view.Y(a.y), bx = view.X(b.x), by = view.Y(b.y);
      var dx = bx - ax, dy = by - ay, L = Math.hypot(dx, dy) || 1;
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(ax + dx / L * 4000, ay + dy / L * 4000);
      ctx.stroke();
    };
    extend(s.A, s.C);
    extend(s.B, s.D);

    var ic = s.ev ? s.ev.ic : null;
    if (ic) {
      var icG = lay.tr(ic);
      var ix = view.X(icG.x), iy = view.Y(icG.y);
      if (ix > view.pad.l && ix < view.w - view.pad.r && iy > view.pad.t && iy < view.h - view.pad.b) {
        ctx.setLineDash([]);
        ctx.beginPath();
        ctx.arc(ix, iy, 4, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(157,123,255,0.85)';
        ctx.fill();
        tag(ctx, 'IC 瞬心', ix + 8, iy - 12, '#b9a4ff', 'left');
      }
    }

    var rc = lay.rcGround;
    ctx.setLineDash([4, 5]);
    ctx.strokeStyle = 'rgba(157,123,255,0.42)';
    ctx.beginPath();
    ctx.moveTo(view.X(s.CP.x), view.Y(s.CP.y));
    ctx.lineTo(view.X(rc.x), view.Y(rc.y));
    ctx.stroke();
    ctx.setLineDash([]);
    var rx = view.X(rc.x), ry = view.Y(rc.y);
    ctx.beginPath();
    ctx.arc(rx, ry, 4.2, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(157,123,255,0.9)';
    ctx.fill();
    tag(ctx, 'RC 侧倾中心 ' + rc.y.toFixed(0) + ' mm', rx + 8, ry + 15, '#b9a4ff', 'left');
    ctx.restore();
  }

  function drawSuspensionSide(ctx, s, view, opt) {
    var X = view.X, Y = view.Y, sc = view.scale;
    var lw = opt.width || 5.5;

    /* 轮胎 */
    if (opt.tire) {
      ctx.save();
      ctx.translate(X(s.W.x), Y(s.W.y));
      ctx.rotate(s.gamma);
      var tw = s.tireW * sc, tr = s.R * sc;
      var grad = ctx.createLinearGradient(-tw / 2, 0, tw / 2, 0);
      grad.addColorStop(0, '#0e1726');
      grad.addColorStop(0.45, '#1a2740');
      grad.addColorStop(0.55, '#1a2740');
      grad.addColorStop(1, '#0e1726');
      roundRect(ctx, -tw / 2, -tr, tw, 2 * tr, Math.min(22, tw * 0.4));
      ctx.fillStyle = grad;
      ctx.fill();
      ctx.strokeStyle = COL.tireStroke;
      ctx.lineWidth = 1.4;
      ctx.stroke();

      roundRect(ctx, -tw / 2 + 3.5, -tr + 6, tw - 7, 2 * tr - 12, Math.min(18, tw * 0.32));
      ctx.strokeStyle = 'rgba(190,212,238,0.20)';
      ctx.lineWidth = 1;
      ctx.stroke();

      roundRect(ctx, -tw * 0.36, -tr * 0.62, tw * 0.72, tr * 1.24, 10);
      ctx.fillStyle = COL.rimFill;
      ctx.fill();
      ctx.strokeStyle = COL.rimStroke;
      ctx.lineWidth = 1.1;
      ctx.stroke();

      ctx.strokeStyle = 'rgba(120,150,190,0.5)';
      ctx.lineWidth = 1;
      for (var k = 0; k < 5; k++) {
        var a = k / 5 * Math.PI * 2;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(Math.cos(a) * tr * 0.55, Math.sin(a) * tr * 0.55);
        ctx.stroke();
      }
      ctx.beginPath();
      ctx.arc(0, 0, 5, 0, Math.PI * 2);
      ctx.fillStyle = '#2c3d58';
      ctx.fill();
      ctx.strokeStyle = '#7d96b5';
      ctx.stroke();
      ctx.restore();

      /* 接地面 */
      ctx.save();
      ctx.translate(X(s.CP.x), Y(s.CP.y));
      ctx.rotate(s.gamma);
      ctx.beginPath();
      ctx.ellipse(0, 0, Math.max(6, tw * 0.40), 3.2, 0, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(255,159,67,0.85)';
      ctx.fill();
      ctx.restore();
    }

    /* 连杆 */
    var drawLink = function (a, b, color, width) {
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(X(a.x), Y(a.y));
      ctx.lineTo(X(b.x), Y(b.y));
      if (!opt.ghost) {
        ctx.strokeStyle = 'rgba(8,15,27,0.9)';
        ctx.lineWidth = width + 5;
        ctx.stroke();
      }
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.stroke();
    };
    drawLink(s.A, s.C, opt.color, lw);
    drawLink(s.B, s.D, opt.color, lw * 0.9);

    /* 立轴 */
    if (opt.ghost) {
      ctx.strokeStyle = opt.color;
      ctx.lineWidth = lw * 0.7;
      ctx.beginPath();
      ctx.moveTo(X(s.C.x), Y(s.C.y));
      ctx.lineTo(X(s.D.x), Y(s.D.y));
      ctx.stroke();
    } else {
      drawUprightShape(ctx, s.C, s.D, X, Y);
    }

    /* 轮毂连接 */
    var hub = {
      x: s.C.x + s.u.x * s.dW,
      y: s.C.y + s.u.y * s.dW
    };
    ctx.strokeStyle = opt.ghost ? opt.color : 'rgba(200,216,234,0.95)';
    ctx.lineWidth = opt.ghost ? 1.5 : 4;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(X(hub.x), Y(hub.y));
    ctx.lineTo(X(s.W.x), Y(s.W.y));
    ctx.stroke();
    if (!opt.ghost) {
      ctx.strokeStyle = 'rgba(220,235,255,0.7)';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(X(s.W.x) - 6, Y(s.W.y));
      ctx.lineTo(X(s.W.x) + 6, Y(s.W.y));
      ctx.moveTo(X(s.W.x), Y(s.W.y) - 6);
      ctx.lineTo(X(s.W.x), Y(s.W.y) + 6);
      ctx.stroke();
    }

    /* 弹簧 */
    if (opt.spring) {
      drawSpring(ctx, X(s.P.x), Y(s.P.y), X(s.S.x), Y(s.S.y), opt.ghost ? 'rgba(61,220,151,0.18)' : COL.spring);
    }

    /* 铰点 */
    if (opt.joints) {
      joint(ctx, X(s.A.x), Y(s.A.y), opt.color);
      joint(ctx, X(s.B.x), Y(s.B.y), opt.color);
      joint(ctx, X(s.C.x), Y(s.C.y), COL.forceLower);
      joint(ctx, X(s.D.x), Y(s.D.y), COL.forceUpper);
    }
  }

  function drawUprightShape(ctx, C, D, X, Y) {
    var ax = X(C.x), ay = Y(C.y), bx = X(D.x), by = Y(D.y);
    var dx = bx - ax, dy = by - ay, L = Math.hypot(dx, dy) || 1;
    var nx = -dy / L, ny = dx / L;
    var w1 = 9, w2 = 6.5;
    ctx.beginPath();
    ctx.moveTo(ax + nx * w1, ay + ny * w1);
    ctx.lineTo(bx + nx * w2, by + ny * w2);
    ctx.lineTo(bx - nx * w2, by - ny * w2);
    ctx.lineTo(ax - nx * w1, ay - ny * w1);
    ctx.closePath();
    ctx.fillStyle = '#22334c';
    ctx.fill();
    ctx.strokeStyle = COL.upright;
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }

  function drawSpring(ctx, x1, y1, x2, y2, color) {
    var dx = x2 - x1, dy = y2 - y1;
    var L = Math.hypot(dx, dy) || 1;
    var ux = dx / L, uy = dy / L;
    var nx = -uy, ny = ux;
    var lead = Math.max(7, Math.min(16, L * 0.14));
    var coils = 9;
    var amp = 6.5;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.1;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x1 + ux * lead, y1 + uy * lead);
    var span = L - lead * 2;
    for (var i = 0; i <= coils; i++) {
      var t = lead + span * (i / coils);
      var side = (i % 2 === 0) ? 1 : -1;
      ctx.lineTo(x1 + ux * t + nx * amp * side, y1 + uy * t + ny * amp * side);
    }
    ctx.lineTo(x2, y2);
    ctx.stroke();
    ctx.lineWidth = 2.6;
    ctx.beginPath();
    ctx.moveTo(x1 + nx * 7.5, y1 + ny * 7.5);
    ctx.lineTo(x1 - nx * 7.5, y1 - ny * 7.5);
    ctx.moveTo(x2 + nx * 7.5, y2 + ny * 7.5);
    ctx.lineTo(x2 - nx * 7.5, y2 - ny * 7.5);
    ctx.stroke();
    ctx.restore();
  }

  function drawForceArrows(ctx, s, view, withLabels) {
    var f = s.f;
    if (!f) return;
    var items = [
      { from: s.CP, vec: { x: 0, y: s.FzGround != null ? s.FzGround : state.Fz }, color: COL.forceZ, name: 'Fz' },
      { from: s.CP, vec: { x: s.FyGround || 0, y: 0 }, color: COL.forceY, name: 'Fy', noLabel: true },
      { from: s.D, vec: mul(f.eU, f.Fu), color: COL.forceUpper, name: '上臂' },
      { from: s.C, vec: f.FC, color: COL.forceLower, name: '下球头' },
      { from: s.S, vec: mul(f.eS, f.Fs), color: COL.forceSpring, name: '弹簧', noLabel: true },
      { from: s.A, vec: f.RA, color: COL.forceRA, name: 'A 反力' }
    ];
    var maxMag = view.forceMax || 1;
    items.forEach(function (it) {
      it.mag = Math.hypot(it.vec.x, it.vec.y);
      if (!isFinite(it.mag) || it.mag < 1) return;
      var len = 38 + 50 * (it.mag / maxMag);
      var ux = it.vec.x / it.mag, uy = -it.vec.y / it.mag;
      var sx = view.X(it.from.x), sy = view.Y(it.from.y);
      var ex = sx + ux * len, ey = sy + uy * len;
      arrow(ctx, sx, sy, ex, ey, it.color, 2.2);
      if (!withLabels || it.noLabel) return;
      var label = it.name + ' ' + (it.mag / 1000).toFixed(2) + ' kN';
      var ax, ay, prefer;
      if (it.from === s.CP) {
        /* 接地点力标在地面下方，避免与球头/立轴标注拥挤 */
        ax = sx; ay = sy + 8;
        prefer = ['down', 'left', 'right'];
      } else {
        var pxn = -uy, pyn = ux;
        ax = sx + ux * len * 0.62 + pxn * 14;
        ay = sy + uy * len * 0.62 + pyn * 14;
        prefer = pxn > 0.3 ? ['right', 'up', 'down', 'left']
          : pxn < -0.3 ? ['left', 'up', 'down', 'right']
          : ['up', 'down', 'right', 'left'];
      }
      drawLabel(ctx, label, ax, ay, it.color, prefer, { w: view.w, h: view.h });
    });
  }

  function drawAnnotations(ctx, view, lay) {
    var X = view.X, Y = view.Y;
    var bounds = { w: view.w, h: view.h };
    var pointTag = function (txt, x, y, color) {
      ctx.font = 'bold 10px ' + MONO;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.lineWidth = 3.5;
      ctx.strokeStyle = 'rgba(6,12,22,0.92)';
      ctx.strokeText(txt, x, y);
      ctx.fillStyle = color;
      ctx.fillText(txt, x, y);
    };

    [['left', lay.left], ['right', lay.right]].forEach(function (pair) {
      var sd = pair[1], side = pair[0];
      var dir = sd.mirror ? -1 : 1;

      pointTag('A', X(sd.A.x) - 12, Y(sd.A.y) + 9, '#7fb6ff');
      pointTag('B', X(sd.B.x) - 12, Y(sd.B.y) - 9, '#7fb6ff');
      pointTag('C', X(sd.C.x) + 12, Y(sd.C.y) + 9, COL.forceLower);
      pointTag('D', X(sd.D.x) + 12, Y(sd.D.y) - 9, COL.forceUpper);
      pointTag('W', X(sd.W.x), Y(sd.W.y) - 16, '#9fb3c8');
      pointTag(side === 'left' ? '左' : '右', X(sd.W.x), Y(sd.W.y + sd.R) + 16, 'rgba(180,200,225,0.6)');

      /* 对地外倾角 */
      drawLabel(ctx, 'γ ' + sd.camberGround.toFixed(2) + '°',
        X(sd.W.x) + dir * 48, Y(sd.W.y) - sd.R * view.scale * 0.42,
        '#7ee0ff', ['up', 'left', 'right'], bounds);

      /* 弹簧力 */
      var mx = (sd.P.x + sd.S.x) / 2, my = (sd.P.y + sd.S.y) / 2;
      drawLabel(ctx, 'Fs ' + (sd.springForce / 1000).toFixed(2) + ' kN',
        X(mx) + (sd.mirror ? -20 : 20), Y(my), '#3ddc97',
        sd.mirror ? ['left', 'up', 'down'] : ['right', 'up', 'down'], bounds);

      /* 接地点合力（Fz / Fy 合在同一标签，左右各一） */
      var fy = Math.abs(sd.FyGround || 0);
      var txt = 'Fz ' + ((sd.FzGround || 0) / 1000).toFixed(2);
      if (fy > 50) txt += ' · Fy ' + (fy / 1000).toFixed(2);
      txt += ' kN';
      drawLabel(ctx, txt, X(sd.CP.x), Y(sd.CP.y) + 14, '#ffb066',
        ['down', 'left', 'right'], bounds);
    });
  }

  function drawCG(ctx, view, lay) {
    var p = state.params;
    var cg = lay.tr({ x: 0, y: p.hcg });
    var x = view.X(cg.x), y = view.Y(cg.y);
    if (x < view.pad.l + 6 || x > view.w - view.pad.r - 6 || y < view.pad.t + 6) return;
    ctx.strokeStyle = '#ffd166';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(x, y, 6, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(x - 9, y); ctx.lineTo(x + 9, y);
    ctx.moveTo(x, y - 9); ctx.lineTo(x, y + 9);
    ctx.stroke();
    arrow(ctx, x, y + 8, x, y + 46, '#ffd166', 2.2);
    drawLabel(ctx, 'CG h=' + p.hcg.toFixed(0), x - 12, y - 12, '#ffd166', ['left', 'up', 'right'], { w: view.w, h: view.h });
    drawLabel(ctx, 'W ' + (2 * state.Fz / 1000).toFixed(2) + ' kN', x, y + 58, '#ffd166', ['down', 'left', 'right'], { w: view.w, h: view.h });
  }

  function drawScaleBar(ctx, view) {
    var target = 140;
    var candidates = [25, 50, 100, 200, 250, 500];
    var mm = 100;
    for (var i = 0; i < candidates.length; i++) {
      if (candidates[i] * view.scale <= target) mm = candidates[i];
    }
    var px = mm * view.scale;
    var x = view.w - view.pad.r - px - 12;
    var y = view.h - 14;
    ctx.strokeStyle = 'rgba(160,190,225,0.55)';
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + px, y);
    ctx.moveTo(x, y - 4);
    ctx.lineTo(x, y + 3);
    ctx.moveTo(x + px, y - 4);
    ctx.lineTo(x + px, y + 3);
    ctx.stroke();
    ctx.font = '9.5px ' + MONO;
    ctx.fillStyle = 'rgba(160,190,225,0.75)';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'bottom';
    ctx.fillText(mm + ' mm', x + px / 2, y - 5);
  }

  /* ------------------------------------------------------------------ */
  /* 曲线                                                                */
  /* ------------------------------------------------------------------ */

  function renderCharts() {
    if (!state.sweep.length) {
      ['chart1', 'chart2', 'chart3'].forEach(function (id) {
        var f = fitCanvas($(id));
        f.ctx.fillStyle = 'rgba(125,144,171,0.5)';
        f.ctx.font = '11px ' + MONO;
        f.ctx.textAlign = 'center';
        f.ctx.fillText('—', f.w / 2, f.h / 2);
      });
      return;
    }
    var xs = state.sweep.map(function (s) { return s.travel; });
    var ct = state.controlMode === 'travel' ? state.travelR : state.derived.R;
    drawChart($('chart1'), xs, state.sweep.map(function (s) { return s.camber; }), ct, '#5aa9ff', 1);
    drawChart($('chart2'), xs, state.sweep.map(function (s) { return s.halfTrack; }), ct, '#ffb454', 0);
    drawChart($('chart3'), xs, state.sweep.map(function (s) { return s.springForce / 1000; }), ct, '#3ddc97', 1);
  }

  function drawChart(cv, xs, ys, travel, color, dec) {
    var f = fitCanvas(cv);
    var ctx = f.ctx, w = f.w, h = f.h;
    var ml = 36, mr = 12, mt = 8, mb = 18;
    var pw = w - ml - mr, ph = h - mt - mb;
    if (pw < 30 || ph < 26) return;

    var x0 = xs[0], x1 = xs[xs.length - 1];
    var ymin = Infinity, ymax = -Infinity;
    for (var i = 0; i < ys.length; i++) {
      if (ys[i] < ymin) ymin = ys[i];
      if (ys[i] > ymax) ymax = ys[i];
    }
    if (!isFinite(ymin) || !isFinite(ymax)) return;
    if (ymax - ymin < 1e-9) { ymin -= 1; ymax += 1; }
    var padY = (ymax - ymin) * 0.14;
    ymin -= padY; ymax += padY;

    var X = function (v) { return ml + (v - x0) / (x1 - x0) * pw; };
    var Y = function (v) { return mt + (ymax - v) / (ymax - ymin) * ph; };

    ctx.lineWidth = 1;
    ctx.strokeStyle = 'rgba(70,110,170,0.13)';
    for (var g = 0; g <= 4; g++) {
      var gx = ml + pw * g / 4;
      ctx.beginPath(); ctx.moveTo(gx + 0.5, mt); ctx.lineTo(gx + 0.5, mt + ph); ctx.stroke();
    }
    for (g = 0; g <= 3; g++) {
      var gy = mt + ph * g / 3;
      ctx.beginPath(); ctx.moveTo(ml, gy + 0.5); ctx.lineTo(ml + pw, gy + 0.5); ctx.stroke();
    }

    if (ymin < 0 && ymax > 0) {
      ctx.strokeStyle = 'rgba(120,160,220,0.28)';
      ctx.beginPath();
      ctx.moveTo(ml, Y(0));
      ctx.lineTo(ml + pw, Y(0));
      ctx.stroke();
    }

    var grad = ctx.createLinearGradient(0, mt, 0, mt + ph);
    grad.addColorStop(0, hexA(color, 0.22));
    grad.addColorStop(1, hexA(color, 0.01));
    ctx.beginPath();
    ctx.moveTo(X(xs[0]), Y(ys[0]));
    for (i = 1; i < xs.length; i++) ctx.lineTo(X(xs[i]), Y(ys[i]));
    var base = Y(clamp(0, ymin, ymax));
    ctx.lineTo(X(xs[xs.length - 1]), base);
    ctx.lineTo(X(xs[0]), base);
    ctx.closePath();
    ctx.fillStyle = grad;
    ctx.fill();

    ctx.beginPath();
    ctx.moveTo(X(xs[0]), Y(ys[0]));
    for (i = 1; i < xs.length; i++) ctx.lineTo(X(xs[i]), Y(ys[i]));
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.7;
    ctx.lineJoin = 'round';
    ctx.stroke();

    var yv = ys[0];
    for (i = 1; i < xs.length; i++) {
      if (travel >= xs[i - 1] && travel <= xs[i]) {
        var t = (travel - xs[i - 1]) / (xs[i] - xs[i - 1] || 1);
        yv = ys[i - 1] + (ys[i] - ys[i - 1]) * t;
        break;
      }
    }
    var mx = clamp(X(travel), ml, ml + pw);
    ctx.save();
    ctx.setLineDash([3, 4]);
    ctx.strokeStyle = 'rgba(200,225,255,0.25)';
    ctx.beginPath();
    ctx.moveTo(mx, mt);
    ctx.lineTo(mx, mt + ph);
    ctx.stroke();
    ctx.restore();
    ctx.beginPath();
    ctx.arc(mx, Y(yv), 3.2, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = 'rgba(8,14,24,0.9)';
    ctx.lineWidth = 1.5;
    ctx.stroke();

    ctx.font = '10px ' + MONO;
    ctx.fillStyle = 'rgba(150,170,196,0.95)';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    ctx.fillText(ymax.toFixed(dec), ml - 5, mt + 3);
    ctx.fillText(ymin.toFixed(dec), ml - 5, mt + ph - 3);
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText('−80', ml, mt + ph + 5);
    ctx.textAlign = 'right';
    ctx.fillText('+80', ml + pw, mt + ph + 5);
    ctx.textAlign = 'center';
    ctx.fillText('0', ml + pw / 2, mt + ph + 5);
  }

  function hexA(hex, a) {
    var h = hex.replace('#', '');
    return 'rgba(' + parseInt(h.substring(0, 2), 16) + ',' +
      parseInt(h.substring(2, 4), 16) + ',' +
      parseInt(h.substring(4, 6), 16) + ',' + a + ')';
  }

  /* ------------------------------------------------------------------ */
  /* HUD / 结果                                                          */
  /* ------------------------------------------------------------------ */

  function renderHud() {
    var lay = state.layout;
    if (!lay) { $('hud').innerHTML = ''; return; }
    var ab = state.activeBeam;
    var abTxt = lay.balanced ? '0' : (ab ? (ab.balanced ? ab.Mextra.toFixed(0) : '无解') : '—');
    var chips = [
      ['侧倾', (lay.phi / DEG).toFixed(2) + '°'],
      ['升沉', (lay.ty >= 0 ? '+' : '') + lay.ty.toFixed(0) + ' mm'],
      ['梁角', (lay.beam.beta / DEG).toFixed(2) + '°'],
      ['左轮荷', (lay.left.FzGround / 1000).toFixed(2) + ' kN'],
      ['右轮荷', (lay.right.FzGround / 1000).toFixed(2) + ' kN'],
      ['弹簧 L/R', (lay.left.springForce / 1000).toFixed(2) + ' / ' + (lay.right.springForce / 1000).toFixed(2) + ' kN'],
      ['ay', (state.params.ay || 0).toFixed(2) + ' g'],
      ['需补充 M', lay.Mext.toFixed(0) + ' N·m'],
      ['梁附加 M', abTxt + ' N·m']
    ];
    $('hud').innerHTML = chips.map(function (c) {
      return '<div class="chip">' + c[0] + '<b>' + c[1] + '</b></div>';
    }).join('');
  }

  function angleBetween(a, b) {
    var la = Math.hypot(a.x, a.y), lb = Math.hypot(b.x, b.y);
    if (!la || !lb) return 0;
    var c = (a.x * b.x + a.y * b.y) / (la * lb);
    return Math.acos(Math.max(-1, Math.min(1, c))) / DEG;
  }

  function drawLeverArms(ctx, view, lay) {
    var bounds = { w: view.w, h: view.h };
    var pivG = lay.tr(lay.beam.pivot);
    [['L', lay.left], ['R', lay.right]].forEach(function (pair) {
      var s = pair[1];
      if (!s.body) return;
      var fc = s.f.FC;
      var mag = Math.hypot(fc.x, fc.y);
      if (mag > 1) {
        var e = { x: fc.x / mag, y: fc.y / mag };
        var t = (s.C.x - s.A.x) * e.x + (s.C.y - s.A.y) * e.y;
        var foot = { x: s.C.x - e.x * t, y: s.C.y - e.y * t };
        var d = Math.abs((s.C.x - s.A.x) * e.y - (s.C.y - s.A.y) * e.x);
        leverLine(ctx, view, s.A, foot, '#ffd166', 'd_C' + pair[0] + ' ' + d.toFixed(0) + ' mm', bounds);
      }
      var es = s.f.eS;
      var t2 = (s.P.x - pivG.x) * es.x + (s.P.y - pivG.y) * es.y;
      var foot2 = { x: s.P.x - es.x * t2, y: s.P.y - es.y * t2 };
      var d2 = Math.abs((s.P.x - pivG.x) * es.y - (s.P.y - pivG.y) * es.x);
      leverLine(ctx, view, pivG, foot2, '#3ddc97', 'd_P' + pair[0] + ' ' + d2.toFixed(0) + ' mm', bounds);
    });
  }

  function leverLine(ctx, view, from, to, color, text, bounds) {
    var X = view.X, Y = view.Y;
    var x1 = X(from.x), y1 = Y(from.y), x2 = X(to.x), y2 = Y(to.y);
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.75;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;
    var ux = x2 - x1, uy = y2 - y1;
    var L = Math.hypot(ux, uy) || 1;
    ux /= L; uy /= L;
    var nx = -uy, ny = ux, s = 7;
    ctx.beginPath();
    ctx.moveTo(x2 - ux * s, y2 - uy * s);
    ctx.lineTo(x2 - ux * s + nx * s, y2 - uy * s + ny * s);
    ctx.lineTo(x2 + nx * s, y2 + ny * s);
    ctx.stroke();
    ctx.restore();
    drawLabel(ctx, text, x2, y2 - 12, color, ['up', 'left', 'right'], bounds);
  }

  function ftag(ctx, text, x, y, color, align) {
    ctx.font = '10px ' + MONO;
    var tw = ctx.measureText(text).width + 6;
    var hh = 15;
    var tx = align === 'right' ? x - tw : align === 'center' ? x - tw / 2 : x;
    ctx.fillStyle = 'rgba(6,12,22,0.85)';
    roundRect(ctx, tx, y - hh / 2, tw, hh, 3);
    ctx.fill();
    ctx.fillStyle = color;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, tx + 3, y + 0.5);
  }

  function fbdVec(ctx, x, y, v, color, mag, maxMag) {
    var m = Math.hypot(v.x, v.y);
    if (m < 1e-6) return;
    var len = 16 + 26 * (mag / Math.max(1, maxMag));
    var ux = v.x / m, uy = -v.y / m;
    arrow(ctx, x, y, x + ux * len, y + uy * len, color, 1.7);
  }

  function renderFBD() {
    var lay = state.layout;
    if (!lay) return;
    drawArmFBD($('fbdL'), lay.left, 'left');
    drawArmFBD($('fbdR'), lay.right, 'right');
    var setVal = function (id, sd) {
      var el = $(id);
      if (!el || !sd.body) return;
      var fc = Math.hypot(sd.body.FC.x, sd.body.FC.y) / 1000;
      el.textContent = 'F_C ' + fc.toFixed(2) + ' · F_S ' + (sd.springForce / 1000).toFixed(2) + ' kN';
    };
    setVal('fbdLVal', lay.left);
    setVal('fbdRVal', lay.right);
  }

  function drawArmFBD(cv, sd, sideTag) {
    var f = fitCanvas(cv);
    var ctx = f.ctx, w = f.w, h = f.h;
    var bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, '#0b1627');
    bg.addColorStop(1, '#080f1c');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    var g = sd.bg, b = sd.body;
    if (!g || !b) {
      ctx.fillStyle = COL.muted;
      ctx.font = '11px ' + MONO;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('—', w / 2, h / 2);
      return;
    }

    var L1 = Math.hypot(g.C.x - g.A.x, g.C.y - g.A.y);
    var L2 = Math.hypot(g.D.x - g.B.x, g.D.y - g.B.y);
    var scale = Math.min((w - 100) / L1, 1.05);
    var x0 = 36;
    var yUp = 26;
    var yLow = h - 60;
    var Cx = x0 + L1 * scale;
    var Dx = x0 + L2 * scale;
    var Sx = x0 + 0.62 * L1 * scale;

    var maxMag = Math.max(
      Math.hypot(b.RA.x, b.RA.y), Math.hypot(b.FC.x, b.FC.y),
      Math.abs(b.Fs), Math.abs(b.Fu), 1
    );

    var bar = function (x1, x2, y, color, width) {
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(x1, y);
      ctx.lineTo(x2, y);
      ctx.strokeStyle = 'rgba(8,15,27,0.9)';
      ctx.lineWidth = width + 4;
      ctx.stroke();
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.stroke();
    };
    var dot = function (x, y, color, r) {
      ctx.beginPath();
      ctx.arc(x, y, r || 4, 0, Math.PI * 2);
      ctx.fillStyle = '#0b1525';
      ctx.fill();
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.6;
      ctx.stroke();
    };
    var letter = function (txt, x, y, color) {
      ctx.font = 'bold 9px ' + MONO;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.lineWidth = 3;
      ctx.strokeStyle = 'rgba(6,12,22,0.92)';
      ctx.strokeText(txt, x, y);
      ctx.fillStyle = color;
      ctx.fillText(txt, x, y);
    };

    /* 上臂 */
    bar(x0, Dx, yUp, COL.forceUpper, 4.5);
    dot(x0, yUp, '#7fb6ff');
    dot(Dx, yUp, COL.forceUpper);
    letter('B', x0, yUp - 11, '#7fb6ff');
    letter('D', Dx, yUp - 11, COL.forceUpper);
    var fuMag = Math.abs(b.Fu);
    var dDir = b.Fu >= 0 ? -1 : 1;   // 臂上 D 端受力 = -Fu eU
    var bDir = -dDir;
    if (fuMag > 1) {
      fbdVec(ctx, x0, yUp, { x: bDir, y: 0 }, COL.forceUpper, fuMag, maxMag);
      fbdVec(ctx, Dx, yUp, { x: dDir, y: 0 }, COL.forceUpper, fuMag, maxMag);
    }
    ftag(ctx, 'F_B ' + (fuMag / 1000).toFixed(2) + ' kN', x0 + 6, yUp + 16, COL.forceUpper, 'left');
    ftag(ctx, 'F_D ' + (fuMag / 1000).toFixed(2) + ' kN', Dx + 4, yUp + 16, COL.forceUpper, 'left');
    ftag(ctx, '二力杆  M_B = M_D = 0', (x0 + Dx) / 2, yUp - 14, COL.muted, 'center');

    /* 下臂 */
    bar(x0, Cx, yLow, COL.link, 6);
    dot(x0, yLow, '#7fb6ff');
    dot(Sx, yLow, COL.forceSpring, 3.4);
    dot(Cx, yLow, COL.forceLower);
    letter('A', x0, yLow + 12, '#7fb6ff');
    letter('S', Sx, yLow - 11, COL.forceSpring);
    letter('C', Cx, yLow + 12, COL.forceLower);

    var e1 = unit({ x: g.C.x - g.A.x, y: g.C.y - g.A.y });
    var e2 = { x: -e1.y, y: e1.x };
    var toL = function (v) { return { x: v.x * e1.x + v.y * e1.y, y: v.x * e2.x + v.y * e2.y }; };
    var RA = toL(b.RA);
    var FC = toL({ x: -b.FC.x, y: -b.FC.y });
    var FS = toL({ x: b.Fs * b.eS.x, y: b.Fs * b.eS.y });

    /* 力臂先画，避免虚线压住标签 */
    var eC = unit(FC);
    var eS = unit(FS);
    var sxL = 0.62 * L1;
    var footCmm = { x: L1 * (1 - eC.x * eC.x), y: -L1 * eC.x * eC.y };
    var footSmm = { x: sxL * (1 - eS.x * eS.x), y: -sxL * eS.x * eS.y };
    var dC = Math.abs(L1 * eC.y);
    var dS = Math.abs(sxL * eS.y);
    var ray = function (foot, d, color) {
      var len = Math.hypot(foot.x, foot.y);
      if (len < 1 || d < 1) return;
      var ux = foot.x / len, uy = -foot.y / len;
      var L = 24;
      var x2 = x0 + ux * L, y2 = yLow + uy * L;
      ctx.save();
      ctx.setLineDash([3, 3]);
      ctx.strokeStyle = color;
      ctx.globalAlpha = 0.85;
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.moveTo(x0, yLow);
      ctx.lineTo(x2, y2);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(x2 - uy * 4, y2 + ux * 4);
      ctx.lineTo(x2 + uy * 4, y2 - ux * 4);
      ctx.stroke();
      ctx.restore();
    };
    ray(footCmm, dC, 'rgba(77,208,225,0.9)');
    ray(footSmm, dS, 'rgba(61,220,151,0.9)');

    fbdVec(ctx, x0, yLow, RA, COL.forceRA, Math.hypot(RA.x, RA.y), maxMag);
    fbdVec(ctx, Cx, yLow, FC, COL.forceLower, Math.hypot(FC.x, FC.y), maxMag);
    fbdVec(ctx, Sx, yLow, FS, COL.forceSpring, Math.hypot(FS.x, FS.y), maxMag);

    ftag(ctx, 'R_A ' + (Math.hypot(b.RA.x, b.RA.y) / 1000).toFixed(2) + ' kN', x0 + 8, yLow - 14, COL.forceRA, 'left');
    ftag(ctx, 'F_C ' + (Math.hypot(b.FC.x, b.FC.y) / 1000).toFixed(2) + ' kN', Cx, yLow - 20, COL.forceLower, 'center');
    ftag(ctx, 'F_S ' + (Math.abs(b.Fs) / 1000).toFixed(2) + ' kN', Sx + 8, yLow + 16, COL.forceSpring, 'left');

    var MS = ((g.C.x - g.S.x) * (-b.FC.y) - (g.C.y - g.S.y) * (-b.FC.x)) / 1000;
    ftag(ctx, 'M_A = 0', x0, yLow + 32, '#7fb6ff', 'center');
    ftag(ctx, 'M_C = 0', Cx, yLow + 32, COL.forceLower, 'center');

    ctx.fillStyle = 'rgba(6,12,22,0.72)';
    ctx.fillRect(0, h - 15, w, 15);
    ctx.font = '9px ' + MONO;
    ctx.fillStyle = 'rgba(150,170,196,0.95)';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'bottom';
    ctx.fillText('d_C ' + dC.toFixed(0) + ' mm · d_S ' + dS.toFixed(0) + ' mm · M_S ' + MS.toFixed(0) + ' N·m', x0, h - 3);
    ctx.textAlign = 'right';
    ctx.fillText('力矩逆时针为正', w - 10, h - 3);
  }

  function renderWheelFBD() {
    var lay = state.layout;
    if (!lay) return;
    drawWheelFBD($('wheelL'), lay.left, 'L');
    drawWheelFBD($('wheelR'), lay.right, 'R');
    var setVal = function (id, sd) {
      var el = $(id);
      if (!el) return;
      el.textContent = 'Fz ' + ((sd.FzGround || 0) / 1000).toFixed(2) +
        ' · Fy ' + (Math.abs(sd.FyGround || 0) / 1000).toFixed(2) + ' kN';
    };
    setVal('wheelLVal', lay.left);
    setVal('wheelRVal', lay.right);
  }

  function drawWheelFBD(cv, sd, tag) {
    var f = fitCanvas(cv);
    var ctx = f.ctx, w = f.w, h = f.h;
    var bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, '#0b1627');
    bg.addColorStop(1, '#080f1c');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);
    if (!sd.bg || !sd.body) return;

    var groundY = h - 36;
    var Wc = { x: w - 150, y: groundY - 66 };
    var C = { x: w - 248, y: groundY - 40 };
    var D = { x: w - 262, y: groundY - 124 };
    var CP = { x: Wc.x, y: groundY - 2 };

    /* 地面 */
    ctx.strokeStyle = 'rgba(58,84,120,0.8)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(30, groundY);
    ctx.lineTo(w - 20, groundY);
    ctx.stroke();
    ctx.strokeStyle = 'rgba(58,84,120,0.35)';
    ctx.lineWidth = 1;
    for (var hx = 40; hx < w - 20; hx += 26) {
      ctx.beginPath();
      ctx.moveTo(hx, groundY + 1);
      ctx.lineTo(hx - 6, groundY + 7);
      ctx.stroke();
    }

    /* 轮胎 */
    ctx.save();
    ctx.translate(Wc.x, Wc.y);
    ctx.rotate(sd.gamma || 0);
    roundRect(ctx, -21, -60, 42, 120, 10);
    ctx.fillStyle = '#16233a';
    ctx.fill();
    ctx.strokeStyle = '#527091';
    ctx.lineWidth = 1.3;
    ctx.stroke();
    roundRect(ctx, -13, -42, 26, 84, 6);
    ctx.strokeStyle = 'rgba(160,185,215,0.4)';
    ctx.stroke();
    ctx.restore();

    /* 转向节 / 轮毂 */
    ctx.strokeStyle = COL.upright;
    ctx.lineWidth = 5;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(C.x, C.y);
    ctx.lineTo(D.x, D.y);
    ctx.stroke();
    ctx.strokeStyle = 'rgba(200,216,234,0.9)';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo((C.x + D.x) / 2, (C.y + D.y) / 2);
    ctx.lineTo(Wc.x, Wc.y);
    ctx.stroke();

    var dot = function (x, y, color) {
      ctx.beginPath();
      ctx.arc(x, y, 4, 0, Math.PI * 2);
      ctx.fillStyle = '#0b1525';
      ctx.fill();
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.6;
      ctx.stroke();
    };
    dot(C.x, C.y, COL.forceLower);
    dot(D.x, D.y, COL.forceUpper);
    dot(Wc.x, Wc.y, 'rgba(200,216,234,0.8)');
    dot(CP.x, CP.y, COL.forceZ);

    var b = sd.body;
    var fc = Math.hypot(b.FC.x, b.FC.y);
    var fd = Math.abs(b.Fu);
    var fz = Math.abs(sd.FzGround || 0);
    var fy = Math.abs(sd.FyGround || 0);
    var maxMag = Math.max(fc, fd, fz, fy, 1);

    var vec = function (x, y, v, color, mag, lw) {
      var m = Math.hypot(v.x, v.y);
      if (m < 1e-6) return;
      var len = 20 + 30 * (mag / maxMag);
      var ux = v.x / m, uy = -v.y / m;
      arrow(ctx, x, y, x + ux * len, y + uy * len, color, lw || 1.8);
    };
    vec(C.x, C.y, b.FC, COL.forceLower, fc);
    vec(D.x, D.y, { x: b.Fu * b.eU.x, y: b.Fu * b.eU.y }, COL.forceUpper, fd);
    if (sd.body.Fext) {
      vec(CP.x, CP.y, { x: 0, y: sd.body.Fext.y }, COL.forceZ, Math.abs(sd.body.Fext.y));
      vec(CP.x, CP.y, { x: sd.body.Fext.x, y: 0 }, COL.forceY, Math.abs(sd.body.Fext.x));
    }

    ftag(ctx, 'Fz ' + (fz / 1000).toFixed(2), CP.x + 14, CP.y - 34, COL.forceZ, 'left');
    ftag(ctx, 'Fy ' + (fy / 1000).toFixed(2), CP.x + (sd.body.Fext.x >= 0 ? 12 : -12), CP.y - 6, COL.forceY, sd.body.Fext.x >= 0 ? 'left' : 'right');
    ftag(ctx, 'F_C ' + (fc / 1000).toFixed(2), C.x - 8, C.y + 18, COL.forceLower, 'right');
    ftag(ctx, 'F_D ' + (fd / 1000).toFixed(2), D.x - 8, D.y - 13, COL.forceUpper, 'right');

    /* 主销轴线 / 磨胎半径 */
    var u = unit({ x: sd.bg.D.x - sd.bg.C.x, y: sd.bg.D.y - sd.bg.C.y });
    var tg = -sd.bg.C.y / (u.y || 1e-9);
    var xkBody = sd.bg.C.x + tg * u.x;
    var scrub = sd.ev ? sd.ev.scrub : (sd.bg.CP.x - xkBody);
    var Cx2 = C.x, Cy2 = C.y;
    var slope = (D.y - C.y) / ((D.x - C.x) || 1e-9);
    var xAtGround = C.x + (groundY - C.y) / slope;
    ctx.save();
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = 'rgba(255,209,102,0.55)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(C.x, C.y);
    ctx.lineTo(D.x, D.y);
    ctx.lineTo(xAtGround, groundY);
    ctx.stroke();
    ctx.restore();
    ftag(ctx, 'scrub ' + scrub.toFixed(0) + ' mm', CP.x, groundY + 16, '#ffd166', 'center');

    var MC = ((sd.bg.CP.x - sd.bg.C.x) * b.Fext.y - (sd.bg.CP.y - sd.bg.C.y) * b.Fext.x) / 1000;
    ftag(ctx, 'M_C(对C) ' + MC.toFixed(0) + ' N·m', C.x - 10, C.y - 16, COL.forceLower, 'right');
    ftag(ctx, 'γ ' + sd.camberGround.toFixed(2) + '°', Wc.x + 30, Wc.y - 60, '#7ee0ff', 'left');
    ftag(ctx, 'ΣF ≈ 0', 36, h - 4, COL.muted, 'left');

    ctx.font = '9px ' + MONO;
    ctx.fillStyle = 'rgba(150,170,196,0.9)';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'bottom';
    ctx.fillText('车轮 + 转向节自由体（车身系）', w - 12, h - 4);
  }

  function renderChassisFBD() {
    var cv = $('chassisFBD');
    if (!cv || !state.layout) return;
    var lay = state.layout, p = state.params;
    var f = fitCanvas(cv), ctx = f.ctx, w = f.w, h = f.h;
    var bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, '#0b1627');
    bg.addColorStop(1, '#080f1c');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    var xMax = p.A.x + 80;
    var sx = (w - 360) / (2 * xMax);
    var yBot = 80, yTop = 700;
    var sy = (h - 46) / (yTop - yBot);
    var X = function (x) { return w / 2 + x * sx; };
    var Y = function (y) { return h - 24 - (y - yBot) * sy; };

    /* 车架 */
    roundRect(ctx, X(-p.A.x - 40), Y(630), (2 * (p.A.x + 40)) * sx, (630 - 110) * sy, 8);
    ctx.fillStyle = 'rgba(120,155,200,0.07)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(130,165,210,0.35)';
    ctx.lineWidth = 1.2;
    ctx.stroke();

    /* 平衡梁 */
    var b = lay.beam;
    var piv = { x: 0, y: p.springTop.y };
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(X(b.PL.x), Y(b.PL.y));
    ctx.lineTo(X(b.PR.x), Y(b.PR.y));
    ctx.strokeStyle = 'rgba(8,15,27,0.9)';
    ctx.lineWidth = 9;
    ctx.stroke();
    ctx.strokeStyle = state.beamLocked ? '#b8c9dd' : '#9fc3e0';
    ctx.lineWidth = 5;
    ctx.stroke();
    [b.PL, b.PR, piv].forEach(function (q) {
      ctx.beginPath();
      ctx.arc(X(q.x), Y(q.y), 4.5, 0, Math.PI * 2);
      ctx.fillStyle = '#142238';
      ctx.fill();
      ctx.strokeStyle = '#cfe0f2';
      ctx.lineWidth = 1.4;
      ctx.stroke();
    });

    var maxMag = 1;
    var items = [];
    [['L', lay.left], ['R', lay.right]].forEach(function (pair) {
      var sd = pair[1], bb = sd.body;
      if (!bb) return;
      items.push({ pt: { x: sd.bg.A.x, y: sd.bg.A.y }, v: { x: -bb.RA.x, y: -bb.RA.y }, color: COL.forceRA, name: 'A' + pair[0] });
      items.push({ pt: { x: sd.bg.B.x, y: sd.bg.B.y }, v: { x: -bb.Fu * bb.eU.x, y: -bb.Fu * bb.eU.y }, color: COL.forceUpper, name: 'B' + pair[0] });
      items.push({ pt: sd.Pbody, v: { x: -bb.Fs * bb.eS.x, y: -bb.Fs * bb.eS.y }, color: COL.forceSpring, name: 'P' + pair[0], noLabel: true });
    });
    items.push({ pt: { x: 0, y: p.hcg }, v: { x: 0, y: -2 * state.Fz }, color: '#ffd166', name: 'W', dx: 10, dy: 18, al: 'left' });
    items.push({ pt: { x: 0, y: p.hcg }, v: { x: 2 * state.Fz * (p.ay || 0), y: 0 }, color: '#ffb066', name: 'F_lat', dx: 10, dy: -12, al: 'left' });
    items.forEach(function (it) {
      it.mag = Math.hypot(it.v.x, it.v.y);
      maxMag = Math.max(maxMag, it.mag);
    });

    var arrowAt = function (pt, v, color, mag) {
      var x = X(pt.x), y = Y(pt.y);
      var m = Math.hypot(v.x, v.y) || 1;
      var len = 18 + 26 * (mag / maxMag);
      arrow(ctx, x, y, x + (v.x / m) * len, y - (v.y / m) * len, color, 1.8);
      return { x: x, y: y, ux: v.x / m, uy: -v.y / m, len: len };
    };

    items.forEach(function (it) {
      var a = arrowAt(it.pt, it.v, it.color, it.mag);
      if (it.noLabel) return;
      var lx, ly, al;
      if (it.dx != null) { lx = a.x + it.dx; ly = a.y + it.dy; al = it.al; }
      else if (a.x > w / 2) { lx = a.x - 10; ly = a.y - 10; al = 'right'; }
      else { lx = a.x + 10; ly = a.y - 10; al = 'left'; }
      ftag(ctx, it.name + ' ' + (it.mag / 1000).toFixed(2) + ' kN', lx, ly, it.color, al);
    });

    /* 弹簧端力标签（显式放在梁端下方） */
    ftag(ctx, 'PL ' + (lay.left.springForce / 1000).toFixed(2) + ' kN', X(b.PL.x) - 8, Y(b.PL.y) + 15, COL.forceSpring, 'right');
    ftag(ctx, 'PR ' + (lay.right.springForce / 1000).toFixed(2) + ' kN', X(b.PR.x) + 8, Y(b.PR.y) + 15, COL.forceSpring, 'left');

    /* 力/力矩汇总 */
    var Fx = 0, Fy = 0, M = 0;
    items.forEach(function (it) {
      Fx += it.v.x; Fy += it.v.y;
      M += it.pt.x * it.v.y - it.pt.y * it.v.x;
    });
    ctx.font = '9.5px ' + MONO;
    ctx.fillStyle = 'rgba(150,170,196,0.95)';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'bottom';
    ctx.fillText('ΣFx ' + (Fx / 1000).toFixed(2) + ' kN · ΣFy ' + (Fy / 1000).toFixed(2) +
      ' kN · ΣM ' + (M / 1e6).toFixed(2) + ' kN·m', 30, h - 4);
    ctx.textAlign = 'right';
    var ab = state.activeBeam;
    var abTxt = lay.balanced ? '已平衡（M_beam 0）' :
      (ab ? ('ΔM_beam ' + (ab.balanced ? ab.Mextra.toFixed(0) : '无解') + ' N·m @ β ' + (ab.beta / DEG).toFixed(2) + '°') : 'ΔM_beam —');
    ctx.fillText('当前残余 M_need ' + lay.Mext.toFixed(0) + ' N·m · ' + abTxt + ' · 逆时针为正', w - 16, h - 4);
    var cval = $('chassisVal');
    if (cval) cval.textContent = 'M_need ' + lay.Mext.toFixed(0) + ' · M_beam ' + abTxt;

    var cg = { x: X(0), y: Y(p.hcg) };
    ctx.strokeStyle = '#ffd166';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(cg.x, cg.y, 5, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(cg.x - 8, cg.y);
    ctx.lineTo(cg.x + 8, cg.y);
    ctx.moveTo(cg.x, cg.y - 8);
    ctx.lineTo(cg.x, cg.y + 8);
    ctx.stroke();
    ftag(ctx, 'CG h=' + p.hcg.toFixed(0), cg.x - 8, cg.y - 12, '#ffd166', 'right');
  }

  /* ------------------------------------------------------------------ */
  /* 整车自由体受力图 + 平衡 / 动力学表                                  */
  /* ------------------------------------------------------------------ */

  function momentArc(ctx, cx, cy, r, positive, color, label) {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 1.5;
    var start = -Math.PI * 0.75, end = Math.PI * 0.75;
    /* 屏幕 y 向下：世界逆时针在屏幕上看是顺时针 */
    var anticlockwise = !positive;
    ctx.beginPath();
    ctx.arc(cx, cy, r, start, end, anticlockwise);
    ctx.stroke();
    var a = anticlockwise ? start : end;
    var dir = anticlockwise ? -1 : 1;
    var tx = -Math.sin(a) * dir, ty = Math.cos(a) * dir;
    var nx = Math.cos(a), ny = Math.sin(a);
    var x = cx + nx * r, y = cy + ny * r, hl = 7;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x - tx * hl + nx * 3, y - ty * hl + ny * 3);
    ctx.lineTo(x - tx * hl - nx * 3, y - ty * hl - ny * 3);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
    if (label) tag(ctx, label, cx + r + 8, cy - r - 4, color, 'left');
  }

  function renderVehicleFBD() {
    var cv = $('vehicleFBD');
    if (!cv) return;
    var f = fitCanvas(cv), ctx = f.ctx, w = f.w, h = f.h;
    var bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, '#0b1627');
    bg.addColorStop(1, '#080f1c');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    var lay = state.layout, va = state.vehicleAnalysis;
    if (!lay || !va) return;
    resetLabelBoxes();
    var p = state.params, vf = va.forces;
    var cg = vf.cg, cpl = vf.cpl, cpr = vf.cpr;
    var bodyHalf = Math.max(Math.abs(cpl.x), Math.abs(cpr.x)) * 0.72;
    var bodyBottom = Math.max(80, p.A.y - 40);
    var bodyTop = Math.max(p.springTop.y + 40, cg.y + 60);

    var xVals = [cg.x, cpl.x, cpr.x, lay.left.W.x, lay.right.W.x, -bodyHalf, bodyHalf];
    var yVals = [0, cg.y, lay.left.W.y, lay.right.W.y, bodyTop, bodyBottom];
    var xMin = Math.min.apply(null, xVals) - 120;
    var xMax = Math.max.apply(null, xVals) + 120;
    var yMin = -50;
    var yMax = Math.max.apply(null, yVals) + 100;
    var pad = { l: 22, r: 22, t: 18, b: 24 };
    var availW = Math.max(10, w - pad.l - pad.r);
    var availH = Math.max(10, h - pad.t - pad.b);
    var worldW = xMax - xMin, worldH = yMax - yMin;
    var scale = Math.min(availW / worldW, availH / worldH);
    var ox = pad.l + (availW - worldW * scale) / 2 - xMin * scale;
    var oy = pad.t + (availH - worldH * scale) / 2 + yMax * scale;
    var X = function (x) { return ox + x * scale; };
    var Y = function (y) { return oy - y * scale; };

    tag(ctx, '横向 = 图中水平（侧向） · 垂向 = 图中竖直（法向） · 纵向（行驶方向）未建模', pad.l + 4, pad.t + 10, 'rgba(165,190,220,0.9)', 'left');

    /* 网格 / 地面 */
    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.l, pad.t, availW, availH);
    ctx.clip();
    for (var gx = Math.floor(xMin / 100) * 100; gx <= xMax; gx += 100) {
      ctx.beginPath();
      ctx.strokeStyle = 'rgba(70,110,170,0.08)';
      ctx.lineWidth = 1;
      ctx.moveTo(X(gx) + 0.5, pad.t);
      ctx.lineTo(X(gx) + 0.5, h - pad.b);
      ctx.stroke();
    }
    for (var gy = 0; gy <= yMax; gy += 100) {
      ctx.beginPath();
      ctx.strokeStyle = 'rgba(70,110,170,0.08)';
      ctx.lineWidth = 1;
      ctx.moveTo(pad.l, Y(gy) + 0.5);
      ctx.lineTo(w - pad.r, Y(gy) + 0.5);
      ctx.stroke();
    }
    ctx.restore();

    ctx.strokeStyle = COL.ground;
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(X(xMin), Y(0));
    ctx.lineTo(X(xMax), Y(0));
    ctx.stroke();
    for (var hx = Math.floor(xMin / 42) * 42; hx < xMax; hx += 42) {
      ctx.beginPath();
      ctx.moveTo(X(hx), Y(0) + 1);
      ctx.lineTo(X(hx) - 9, Y(0) + 10);
      ctx.strokeStyle = 'rgba(58,84,120,0.55)';
      ctx.lineWidth = 1;
      ctx.stroke();
    }

    /* 车身轮廓（随侧倾旋转） */
    var bodyPts = [
      { x: -bodyHalf, y: bodyBottom },
      { x: bodyHalf, y: bodyBottom },
      { x: bodyHalf * 0.90, y: bodyTop },
      { x: -bodyHalf * 0.90, y: bodyTop }
    ].map(function (pt) { return lay.tr(pt); });
    ctx.beginPath();
    bodyPts.forEach(function (q, i) { i ? ctx.lineTo(X(q.x), Y(q.y)) : ctx.moveTo(X(q.x), Y(q.y)); });
    ctx.closePath();
    ctx.fillStyle = 'rgba(120,155,200,0.10)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(140,175,220,0.55)';
    ctx.lineWidth = 1.4;
    ctx.stroke();

    /* 车轮 / 接地点 */
    [lay.left, lay.right].forEach(function (s) {
      ctx.save();
      ctx.translate(X(s.W.x), Y(s.W.y));
      ctx.rotate(s.gamma);
      ctx.beginPath();
      ctx.ellipse(0, 0, Math.max(7, p.tireW * 0.5 * scale), p.R * scale, 0, 0, Math.PI * 2);
      ctx.fillStyle = '#16233a';
      ctx.fill();
      ctx.strokeStyle = '#527091';
      ctx.lineWidth = 1.3;
      ctx.stroke();
      ctx.restore();
      ctx.beginPath();
      ctx.ellipse(X(s.CP.x), Y(s.CP.y), Math.max(5, 8 * scale), 2.5, 0, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(255,159,67,0.9)';
      ctx.fill();
    });

    /* 重心 */
    var cgX = X(cg.x), cgY = Y(cg.y);
    ctx.strokeStyle = '#ffd166';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(cgX, cgY, 6, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(cgX - 9, cgY); ctx.lineTo(cgX + 9, cgY);
    ctx.moveTo(cgX, cgY - 9); ctx.lineTo(cgX, cgY + 9);
    ctx.stroke();
    tag(ctx, 'CG (' + cg.x.toFixed(0) + ', ' + cg.y.toFixed(0) + ')', cgX + 10, cgY - 13, '#ffd166', 'left');

    var bounds = { w: w, h: h };
    var maxF = Math.max(vf.W, Math.abs(vf.Flat), Math.abs(vf.FL.x), Math.abs(vf.FL.y), Math.abs(vf.FR.x), Math.abs(vf.FR.y), 1);
    var vecAt = function (pt, vec, color, label, prefer) {
      var m = Math.hypot(vec.x, vec.y);
      if (m < 1) return;
      var len = 24 + 46 * (m / maxF);
      var ux = vec.x / m, uy = vec.y / m;
      var sx = X(pt.x), sy = Y(pt.y);
      var ex = sx + ux * len, ey = sy - uy * len;
      arrow(ctx, sx, sy, ex, ey, color, 2.2);
      if (label) drawLabel(ctx, label, (sx + ex) / 2, (sy + ey) / 2, color, prefer || ['up', 'down', 'left', 'right'], bounds);
    };

    vecAt(cg, { x: 0, y: -vf.W }, '#ffd166', 'W ' + (vf.W / 1000).toFixed(2) + ' kN', ['down', 'left', 'right']);
    if (Math.abs(vf.Flat) > 1) vecAt(cg, { x: vf.Flat, y: 0 }, '#ffb066', 'F_lat ' + (vf.Flat / 1000).toFixed(2) + ' kN', vf.Flat > 0 ? ['right', 'up', 'down'] : ['left', 'up', 'down']);
    vecAt(cpl, { x: 0, y: vf.FL.y }, COL.forceZ, 'FzL ' + (vf.FL.y / 1000).toFixed(2) + ' kN', ['up', 'left', 'right']);
    vecAt(cpl, { x: vf.FL.x, y: 0 }, COL.forceY, 'FxL ' + (vf.FL.x / 1000).toFixed(2) + ' kN', vf.FL.x >= 0 ? ['right', 'down'] : ['left', 'down']);
    vecAt(cpr, { x: 0, y: vf.FR.y }, COL.forceZ, 'FzR ' + (vf.FR.y / 1000).toFixed(2) + ' kN', ['up', 'right', 'left']);
    vecAt(cpr, { x: vf.FR.x, y: 0 }, COL.forceY, 'FxR ' + (vf.FR.x / 1000).toFixed(2) + ' kN', vf.FR.x >= 0 ? ['right', 'down'] : ['left', 'down']);

    if (Math.abs(vf.mWL) > 1) momentArc(ctx, X(lay.left.W.x), Y(lay.left.W.y), 18, vf.mWL > 0, 'rgba(255,209,102,0.9)', 'M_wL ' + vf.mWL.toFixed(0));
    if (Math.abs(vf.mWR) > 1) momentArc(ctx, X(lay.right.W.x), Y(lay.right.W.y), 18, vf.mWR > 0, 'rgba(255,209,102,0.9)', 'M_wR ' + vf.mWR.toFixed(0));
    if (Math.abs(vf.mcpLReq) > 25) momentArc(ctx, X(cpl.x), Y(cpl.y), 15, vf.mcpLReq > 0, 'rgba(255,123,213,0.9)', 'M_cpL* ' + vf.mcpLReq.toFixed(0));
    if (Math.abs(vf.mcpRReq) > 25) momentArc(ctx, X(cpr.x), Y(cpr.y), 15, vf.mcpRReq > 0, 'rgba(255,123,213,0.9)', 'M_cpR* ' + vf.mcpRReq.toFixed(0));

    ctx.font = '10px ' + MONO;
    ctx.fillStyle = 'rgba(150,170,196,0.95)';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'bottom';
    ctx.fillText('ΣFx ' + vf.sumFx.toFixed(0) + ' N · ΣFz ' + vf.sumFz.toFixed(0) + ' N · ΣM_CG ' + vf.mCG.toFixed(0) + ' N·m', pad.l + 4, h - 5);
    ctx.textAlign = 'right';
    ctx.fillStyle = vf.balanced ? '#3ddc97' : '#ff9f43';
    ctx.fillText(vf.balanced ? '整车平衡' : '整车不平衡 → 见下方动力学', w - pad.r - 4, h - 5);

    var el = $('vehicleFBDVal');
    if (el) el.textContent = vf.balanced ? '平衡' : ('ΣM_CG ' + vf.mCG.toFixed(0) + ' N·m');
  }

  function renderVehicleSummary() {
    var host = $('vehicleSummary');
    if (!host) return;
    var va = state.vehicleAnalysis, lay = state.layout;
    if (!va || !lay) { host.innerHTML = ''; return; }
    var vf = va.forces;
    var fmt = function (v, d) { return (v >= 0 ? '+' : '') + v.toFixed(d); };
    var cell = function (v, d, cls) { return '<td class="num ' + (cls || '') + '">' + fmt(v, d) + '</td>'; };
    var yn = function (ok) { return '<td class="' + (ok ? 'ok' : 'warn') + '">' + (ok ? '✓' : '✗') + '</td>'; };

    var html = '<table class="vtable"><thead><tr><th>接地点 / 轮心</th><th>左轮</th><th>右轮</th></tr></thead><tbody>';
    html += '<tr><td>接地点 (x, y) mm</td><td class="num">' + vf.cpl.x.toFixed(1) + ' , ' + vf.cpl.y.toFixed(1) + '</td><td class="num">' + vf.cpr.x.toFixed(1) + ' , ' + vf.cpr.y.toFixed(1) + '</td></tr>';
    html += '<tr><td>轮心 (x, y) mm</td><td class="num">' + lay.left.W.x.toFixed(1) + ' , ' + lay.left.W.y.toFixed(1) + '</td><td class="num">' + lay.right.W.x.toFixed(1) + ' , ' + lay.right.W.y.toFixed(1) + '</td></tr>';
    html += '<tr><td>横向力 Fx (N)</td>' + cell(vf.FL.x, 1) + cell(vf.FR.x, 1) + '</tr>';
    html += '<tr><td>垂向力 Fz (N)</td>' + cell(vf.FL.y, 1) + cell(vf.FR.y, 1) + '</tr>';
    html += '<tr><td>对轮心力矩 M_w (N·m)</td>' + cell(vf.mWL, 1) + cell(vf.mWR, 1) + '</tr>';
    html += '<tr><td>附着率 μ = |Fx| / Fz</td><td class="num">' + vf.muL.toFixed(3) + '</td><td class="num">' + vf.muR.toFixed(3) + '</td></tr>';
    html += '<tr><td>重心 CG (x, y) mm（地面系，含侧倾）</td><td colspan="2" class="num">' + vf.cg.x.toFixed(1) + ' , ' + vf.cg.y.toFixed(1) + '</td></tr>';
    html += '</tbody></table>';

    html += '<table class="vtable" style="margin-top:8px"><thead><tr><th>整车平衡校核</th><th>数值</th><th>判定</th></tr></thead><tbody>';
    html += '<tr><td>ΣFx = FxL + FxR + W·ay</td>' + cell(vf.sumFx, 1) + yn(Math.abs(vf.sumFx) < BAL_TOL_F) + '</tr>';
    html += '<tr><td>ΣFz = FzL + FzR − W</td>' + cell(vf.sumFz, 1) + yn(Math.abs(vf.sumFz) < BAL_TOL_F) + '</tr>';
    html += '<tr><td>ΣM_CG（对重心）</td>' + cell(vf.mCG, 1) + yn(Math.abs(vf.mCG) < BAL_TOL_M) + '</tr>';
    html += '<tr><td>ΣM_CPL（对左接地点）</td>' + cell(vf.mCPL, 1) + yn(Math.abs(vf.mCPL) < BAL_TOL_M) + '</tr>';
    html += '<tr><td>ΣM_CPR（对右接地点）</td>' + cell(vf.mCPR, 1) + yn(Math.abs(vf.mCPR) < BAL_TOL_M) + '</tr>';
    html += '<tr><td>所需地面总力矩 M_cp,total</td><td class="num">' + fmt(vf.mcpTotalReq, 0) + '</td><td class="' + (Math.abs(vf.mcpTotalReq) < BAL_TOL_M ? 'ok' : 'warn') + '">' + (Math.abs(vf.mcpTotalReq) < BAL_TOL_M ? '✓' : '需地面力矩') + '</td></tr>';
    html += '<tr><td>若左右均分 M_cpL / M_cpR</td><td class="num">' + fmt(vf.mcpLReq, 0) + ' / ' + fmt(vf.mcpRReq, 0) + '</td><td class="' + (Math.abs(vf.mcpLReq) < BAL_TOL_M / 2 && Math.abs(vf.mcpRReq) < BAL_TOL_M / 2 ? 'ok' : 'warn') + '">' + (Math.abs(vf.mcpLReq) < BAL_TOL_M / 2 && Math.abs(vf.mcpRReq) < BAL_TOL_M / 2 ? '✓' : '均分假设') + '</td></tr>';
    html += '<tr><td>结论</td><td colspan="2" class="' + (vf.balanced ? 'ok' : 'warn') + '">' + (vf.balanced ? '整车静力平衡' : '整车不平衡') + '</td></tr>';
    html += '</tbody></table>';
    html += '<div class="joint-note">重心坐标（地面系）：x ' + vf.cg.x.toFixed(1) + ' mm, y ' + vf.cg.y.toFixed(1) + ' mm；已计入侧倾 φ=' + (lay.phi / DEG).toFixed(2) + '° 带来的重心横向偏移和高度变化。前视二维模型：横向=图中水平（侧向），垂向=图中竖直（法向）；纵向（行驶方向）力不在本模型内，按 0 处理。M_cp,total 是地面纯力矩的总需求（自由矢量）；图中 M_cpL*/M_cpR* 按左右均分显示。平衡判据：|ΣFx|、|ΣFz| < ' + BAL_TOL_F + ' N，|ΣM| < ' + BAL_TOL_M + ' N·m；这是数值容差，不是要求严格等于 0。</div>';
    host.innerHTML = html;

    var el = $('vehicleBalanceVal');
    if (el) el.textContent = vf.balanced ? '平衡' : ('不平衡 ' + vf.mCG.toFixed(0) + ' N·m');
  }

  function renderDynamics() {
    var card = $('dynamicsCard');
    var host = $('dynamicsBody');
    if (!card || !host) return;
    var va = state.vehicleAnalysis;
    if (!va || !va.dyn) {
      card.hidden = true;
      host.innerHTML = '';
      return;
    }
    card.hidden = false;
    var d = va.dyn;
    var f2 = function (v, d0) { return (v >= 0 ? '+' : '') + v.toFixed(d0); };
    var mm = d.mass || {};
    var n = d.q ? d.q.length : 2;

    var html = '<div class="dyn-note">前视多体动力学：q = [' + (n === 3 ? 'ty, φ, β' : 'ty, φ') + ']；两接地点贴地约束，行程由 q 反解。各构件按参数页质量分配计入质量/惯量（简化模型默认轮边/A臂/平衡梁为 0）；弹簧力与阻尼按实际长度及长度变化率进入广义力。方程 M(q)·q̈ + c(q,q̇) = Q(q,q̇)，J/H 由中心差分求得。</div>';
    if (d.failed) {
      html += '<div class="joint-note warn">' + (d.note || '动力学求解失败') + '：当前位形超出机构可达范围或质量矩阵奇异。</div>';
      host.innerHTML = html;
      var elF = $('dynamicsVal');
      if (elF) elF.textContent = '动力学不可用';
      return;
    }

    html += '<table class="vtable"><thead><tr><th>广义坐标</th><th>q</th><th>q̇</th><th>q̈</th><th>M 对角</th><th>Q</th></tr></thead><tbody>';
    html += '<label class="dyn-toggle"><input type="checkbox" id="dynHeaveFree"' + (d.constrainHeave ? '' : ' checked') + '> 升沉自由（不勾选 = 按静力平衡约束，q̈_ty = 0）</label>';
    var layNow = state.layout;
    if (layNow && !layNow.solved) {
      html += '<div class="joint-note warn">⚠ 当前侧倾角超出弹簧/行程的静力可达范围：垂向力无法配平（残余 ' + (layNow.vertError || 0).toFixed(0) + ' N），采用最接近的升沉位形，力/动力学结果仅作几何与趋势参考。</div>';
    }
    if (layNow && Math.min(layNow.left.FzGround || 0, layNow.right.FzGround || 0) < 1) {
      html += '<div class="joint-note warn">⚠ 单轮已卸载（接地点 Fz≈0），已接近侧翻；此时轮荷/附着率与部分力矩不再代表稳定行驶工况。</div>';
    }
    var coordNames = ['ty 升沉', 'φ 侧倾', 'β 梁相对角'];
    var units = ['mm', 'rad', 'rad'];
    var vunits = ['mm/s', 'rad/s', 'rad/s'];
    var aunits = ['mm/s²', 'rad/s²', 'rad/s²'];
    var munits = ['kg', 'kg·m²', 'kg·m²'];
    var qunits = ['N', 'N·m', 'N·m'];
    var sc = [1000, 1, 1];
    for (var i = 0; i < n; i++) {
      html += '<tr><td>' + coordNames[i] + '</td><td class="num">' + f2(d.q[i] * sc[i], i === 0 ? 3 : 5) + ' <span class="u">' + units[i] + '</span></td>' +
        '<td class="num">' + f2(d.qd[i] * sc[i], i === 0 ? 2 : 5) + ' <span class="u">' + vunits[i] + '</span></td>' +
        '<td class="num">' + f2(d.qdd[i] * sc[i], i === 0 ? 1 : 4) + ' <span class="u">' + aunits[i] + '</span></td>' +
        '<td class="num">' + d.M[i][i].toExponential(3) + ' <span class="u">' + munits[i] + '</span></td>' +
        '<td class="num">' + f2(d.Q[i], 1) + ' <span class="u">' + qunits[i] + '</span></td></tr>';
    }
    html += '</tbody></table>';
    html += '<div class="joint-note">Q 分解（按自由度分别求和，量级参考）：重力 ' + Qsum(d.Qg, d.q) + ' · 侧向 ' + Qsum(d.Ql, d.q) + ' · 弹簧/阻尼 ' + Qsum(d.Qs, d.q) + ' · 地面侧向 ' + Qsum(d.Qc, d.q) + '。' +
      ' 弹簧：L ' + d.spring.L.toFixed(1) + ' / ' + d.spring.R.toFixed(1) + ' mm，Fs ' + (d.spring.FsL / 1000).toFixed(2) + ' / ' + (d.spring.FsR / 1000).toFixed(2) + ' kN，L̇ ' + f2(d.spring.LdL, 1) + ' / ' + f2(d.spring.LdR, 1) + ' mm/s。</div>';

    html += '<table class="vtable" style="margin-top:8px"><thead><tr><th>构件</th><th>ω (rad/s)</th><th>ω (°/s)</th><th>α (rad/s²)</th><th>α (°/s²)</th></tr></thead><tbody>';
    var linkRow = function (label, q) {
      if (!q) return;
      html += '<tr><td>' + label + '</td><td class="num">' + f2(q.w, 4) + '</td><td class="num">' + f2(q.w / DEG, 2) + '</td><td class="num">' + f2(q.al, 4) + '</td><td class="num">' + f2(q.al / DEG, 1) + '</td></tr>';
    };
    linkRow('车身（簧上质量）', d.links.body);
    linkRow('左下 A 臂', d.links.lowerL);
    linkRow('右下 A 臂', d.links.lowerR);
    linkRow('左上 A 臂', d.links.upperL);
    linkRow('右上 A 臂', d.links.upperR);
    linkRow('左转向节（主销）', d.links.knuckleL);
    linkRow('右转向节（主销）', d.links.knuckleR);
    linkRow('平衡梁', d.links.beam);
    html += '</tbody></table>';

    html += '<table class="vtable" style="margin-top:8px"><thead><tr><th>关键点</th><th>x (mm)</th><th>y (mm)</th><th>vx (mm/s)</th><th>vy (mm/s)</th><th>|v|</th><th>ax (mm/s²)</th><th>ay (mm/s²)</th><th>|a|</th></tr></thead><tbody>';
    var rows = [
      ['整车重心（质量加权）', 'cgAll'],
      ['簧上质心', 'cg'],
      ['A_L 左下臂内点', 'AL'], ['C_L 左下球头', 'CL'],
      ['A_R 右下臂内点', 'AR'], ['C_R 右下球头', 'CR'],
      ['B_L 左上臂内点', 'BL'], ['D_L 左上球头', 'DL'],
      ['B_R 右上臂内点', 'BR'], ['D_R 右上球头', 'DR'],
      ['S_L 左弹簧下支点', 'SL'], ['S_R 右弹簧下支点', 'SR'],
      ['P_L 平衡梁左端', 'PL'], ['P_R 平衡梁右端', 'PR'],
      ['Pivot 平衡梁枢轴', 'PV'],
      ['W_L 左轮心', 'WL'], ['W_R 右轮心', 'WR'],
      ['CP_L 左接地点', 'CPL'], ['CP_R 右接地点', 'CPR']
    ];
    rows.forEach(function (r) {
      var q = d.pts[r[1]];
      if (!q) return;
      html += '<tr><td>' + r[0] + '</td><td class="num">' + q.x.toFixed(1) + '</td><td class="num">' + q.y.toFixed(1) + '</td>' +
        '<td class="num">' + f2(q.vx, 1) + '</td><td class="num">' + f2(q.vy, 1) + '</td><td class="num">' + q.v.toFixed(1) + '</td>' +
        '<td class="num">' + f2(q.ax, 1) + '</td><td class="num">' + f2(q.ay, 1) + '</td><td class="num">' + q.a.toFixed(1) + '</td></tr>';
    });
    html += '</tbody></table>';

    var massTxt = '质量分配：簧上 ' + (mm.ms || 0).toFixed(1) + ' kg（I=' + (mm.Is || 0).toFixed(1) + ' kg·m²） · 轮边 ' + (mm.mu || 0).toFixed(1) + '×2 · A 臂 ' + (mm.ma || 0).toFixed(1) + '×4 · 平衡梁 ' + (mm.mb || 0).toFixed(1) + ' kg；合计 ' + (mm.Mtot || 0).toFixed(1) + ' kg。';
    if (mm.ySground != null) massTxt += ' 按整车重心 hcg=' + state.params.hcg + ' mm 反推簧上质心高度 ' + mm.ySground.toFixed(0) + ' mm。';
    if (mm.warn) massTxt += ' ⚠ ' + mm.warn + '。';
    if (mm.cgWarn) massTxt += ' ⚠ ' + mm.cgWarn + '。';
    html += '<div class="joint-note">' + massTxt + '</div>';

    html += '<div class="joint-note">点速度 v = J·q̇；点加速度 a = J·q̈ + H:(q̇q̇)；角速度/角加速度同理。' +
      (d.constrainHeave ? '升沉按静力平衡约束（q̈_ty=0，约束反力 ' + f2(d.constraintTy, 1) + ' N）；' : '升沉自由（2 自由度联立求解）；') +
      (d.balanced ? '当前为静力平衡位形，φ̈ 应为 0（数值残差来自求解容差）。' : '当前不平衡：ω₀=0 时速度为 0，但 φ̈ 非 0（释放瞬间）。') +
      ' 未建模：轮胎垂向/侧向柔度、纵向力、车身横向平移自由度、弹簧/减振器自身质量、锁止机构柔度；地面侧向力按当前位形冻结。位置/速度/加速度为地面参考系，逆时针为正。</div>';

    host.innerHTML = html;

    var cb = $('dynHeaveFree');
    if (cb) cb.addEventListener('change', function () {
      state.dynConstrainHeave = !this.checked;
      renderAll();
    });

    var el = $('dynamicsVal');
    if (el) el.textContent = (d.balanced ? '平衡 · ' : '') + 'φ̈ ' + f2(d.qdd[1] / DEG, 1) + ' °/s² · ω₀ ' + (d.omega / DEG).toFixed(1) + ' °/s';
  }

  function sumArr(a) { var s = 0; for (var i = 0; i < a.length; i++) s += a[i]; return s; }
  function Qsum(a) {
    var names = ['ty', 'φ', 'β'];
    var parts = [];
    for (var i = 0; i < a.length; i++) parts.push(names[i] + ' ' + a[i].toFixed(1) + (i === 0 ? ' N' : ' N·m'));
    return parts.join(' / ');
  }

  function renderDetails() {
    var host = $('details');
    var lay = state.layout;
    if (!host) return;
    if (!lay) { host.innerHTML = ''; return; }
    var p = state.params;

    var mk = function (sd) {
      var g = sd.bg, b = sd.body;
      if (!g || !b) return null;
      var dx = g.C.x - g.A.x, dy = g.C.y - g.A.y;
      var len = Math.hypot(dx, dy);
      var theta = Math.atan2(dy, Math.abs(dx)) / DEG;
      var angC = angleBetween({ x: -dx, y: -dy }, { x: g.D.x - g.C.x, y: g.D.y - g.C.y });
      var eSp = { x: g.S.x - g.P.x, y: g.S.y - g.P.y };
      var angS = angleBetween({ x: g.C.x - g.S.x, y: g.C.y - g.S.y }, eSp);
      if (angS > 90) angS = 180 - angS;
      var eS = unit(eSp);
      var MS = ((g.S.x - g.A.x) * eS.y - (g.S.y - g.A.y) * eS.x) * b.Fs / 1000;
      var dS = Math.abs(MS) * 1000 / Math.max(1, Math.abs(b.Fs));
      var magC = Math.hypot(b.FC.x, b.FC.y);
      var MC = ((g.C.x - g.A.x) * (-b.FC.y) - (g.C.y - g.A.y) * (-b.FC.x)) / 1000;
      var dC = magC > 1 ? Math.abs(MC) * 1000 / magC : 0;
      return { len: len, theta: theta, angC: angC, angS: angS, dS: dS, MS: MS, magC: magC, MC: MC, dC: dC, sum: MS + MC };
    };

    var L = mk(lay.left), R = mk(lay.right);
    var html = '';
    var row = function (label, a, b, cls) {
      html += '<div class="duo-row"><span>' + label + '</span><b class="' + (cls || '') + '">' + a +
        '</b><b class="' + (cls || '') + '">' + b + '</b></div>';
    };

    if (L && R) {
      html += '<div class="res-card"><div class="res-title"><span>下臂细节</span><em>LEFT / RIGHT</em></div>' +
        '<div class="duo-head"><span></span><b>左</b><b>右</b></div>';
      row('长度 L₁', L.len.toFixed(1) + ' mm', R.len.toFixed(1) + ' mm');
      row('与水平夹角 θ', L.theta.toFixed(2) + '°', R.theta.toFixed(2) + '°');
      row('与转向节夹角', L.angC.toFixed(1) + '°', R.angC.toFixed(1) + '°');
      row('与弹簧夹角（锐角）', L.angS.toFixed(1) + '°', R.angS.toFixed(1) + '°');
      row('弹簧对 A 力臂 d_S', L.dS.toFixed(1) + ' mm', R.dS.toFixed(1) + ' mm', 'key');
      row('弹簧对 A 力矩 M_S', L.MS.toFixed(0) + ' N·m', R.MS.toFixed(0) + ' N·m');
      row('C 点合力 |F_C|', L.magC / 1000 >= 0 ? (L.magC / 1000).toFixed(2) + ' kN' : '—',
        (R.magC / 1000).toFixed(2) + ' kN', 'key');
      row('C 点对 A 力矩 M_C', L.MC.toFixed(0) + ' N·m', R.MC.toFixed(0) + ' N·m');
      row('C 点力臂 d_C', L.dC.toFixed(1) + ' mm', R.dC.toFixed(1) + ' mm', 'key');
      row('校核 M_S + M_C', L.sum.toFixed(0) + ' N·m', R.sum.toFixed(0) + ' N·m');
      html += '<div class="joint-note">θ 为下臂相对水平（外端抬起为正）；M_S、M_C 逆时针为正；力臂为 A 点到力作用线的垂距。</div></div>';
    }

    var b = lay.beam;
    if (lay.left.bg && lay.right.bg && lay.left.body && lay.right.body) {
      var eB = unit({ x: b.PR.x - b.PL.x, y: b.PR.y - b.PL.y });
      var eSL = unit({ x: lay.left.bg.S.x - lay.left.Pbody.x, y: lay.left.bg.S.y - lay.left.Pbody.y });
      var eSR = unit({ x: lay.right.bg.S.x - lay.right.Pbody.x, y: lay.right.bg.S.y - lay.right.Pbody.y });
      var angBL = angleBetween(eB, eSL); if (angBL > 90) angBL = 180 - angBL;
      var angBR = angleBetween(eB, eSR); if (angBR > 90) angBR = 180 - angBR;
      var dL = lay.left.body.Fs ? Math.abs(b.ML) * 1000 / lay.left.body.Fs : 0;
      var dR = lay.right.body.Fs ? Math.abs(b.MR) * 1000 / lay.right.body.Fs : 0;
      var gPL = lay.tr(b.PL), gPR = lay.tr(b.PR);
      var angG = Math.atan2(gPR.y - gPL.y, gPR.x - gPL.x) / DEG;
      var FL = { x: -lay.left.body.Fs * eSL.x, y: -lay.left.body.Fs * eSL.y };
      var FR = { x: -lay.right.body.Fs * eSR.x, y: -lay.right.body.Fs * eSR.y };
      var piv = { x: FL.x + FR.x, y: FL.y + FR.y };

      html += '<div class="res-card"><div class="res-title"><span>平衡梁细节</span><em>BEAM</em></div>';
      var kv = function (label, val, unitTxt, cls) {
        html += '<div class="kv ' + (cls || '') + '"><span>' + label + '</span><b>' + val +
          (unitTxt ? '<span class="u">' + unitTxt + '</span>' : '') + '</b></div>';
      };
      kv('半长 / 枢轴高', p.springTop.x.toFixed(0) + ' / ' + p.springTop.y.toFixed(0), 'mm');
      kv('梁角（相对车身）', (b.beta / DEG).toFixed(2), '°');
      kv('梁角（相对地面）', angG.toFixed(2), '°');
      kv('与左弹簧夹角', angBL.toFixed(1), '°');
      kv('与右弹簧夹角', angBR.toFixed(1), '°');
      kv('左弹簧力臂 d_PL', dL.toFixed(1), 'mm', 'key');
      kv('右弹簧力臂 d_PR', dR.toFixed(1), 'mm', 'key');
      kv('左弹簧力矩 M_L', b.ML.toFixed(0), 'N·m');
      kv('右弹簧力矩 M_R', b.MR.toFixed(0), 'N·m');
      kv('ΣM / 枢轴约束', b.Msum.toFixed(0) + ' / ' + (-b.Msum).toFixed(0), 'N·m');
      kv('枢轴反力（梁→车身）', (piv.x / 1000).toFixed(2) + ' / ' + (piv.y / 1000).toFixed(2), 'kN');
      kv('左端 P_L', 'x ' + b.PL.x.toFixed(0) + ' , y ' + b.PL.y.toFixed(0), 'mm');
      kv('右端 P_R', 'x ' + b.PR.x.toFixed(0) + ' , y ' + b.PR.y.toFixed(0), 'mm');
      html += '<div class="joint-note">夹角为梁/弹簧轴线之间的锐角；力臂为枢轴到弹簧力作用线的垂距；枢轴反力为梁传给车身的力。力臂已在图上叠加，可在控制条取消「力臂」。</div></div>';
    }

    host.innerHTML = html;
  }

  function renderResults() {
    var host = $('results');
    var m = state.model, lay = state.layout, evL = state.evals.L, evR = state.evals.R;
    if (!m || !m.ok || !lay) { host.innerHTML = ''; return; }

    var html = '';
    var section = function (title, note, rows) {
      html += '<div class="res-card"><div class="res-title"><span>' + title + '</span><em>' + (note || '') + '</em></div>';
      rows.forEach(function (r) {
        html += '<div class="kv ' + (r[3] || '') + '"><span>' + r[0] + '</span><b>' + r[1] +
          (r[2] ? '<span class="u">' + r[2] + '</span>' : '') + '</b></div>';
      });
      html += '</div>';
    };

    var rcH = lay.rcGround.y;
    section('车身姿态（地面系）', 'BODY', [
      ['车身侧倾角', signed(lay.phi / DEG, 2), '°', 'key'],
      ['车身高低（升沉）', signed(lay.ty, 1), 'mm'],
      ['侧倾中心高', rcH.toFixed(1), 'mm', 'key'],
      ['前轮距变化', signed(lay.trackChange, 1), 'mm']
    ]);

    var Wtot = 2 * state.Fz;
    var vsum = lay.totalFz != null ? lay.totalFz : ((lay.left.FzGround || 0) + (lay.right.FzGround || 0));
    var vertWarn = Math.abs(vsum - Wtot) > 1 ? 'warn' : '';
    var eqNote = lay.solved ? 'VERTICAL' : 'KINEMATIC / 未平衡';
    var ab = state.activeBeam;
    var abVal = lay.balanced ? '0' : (ab ? (ab.balanced ? ab.Mextra.toFixed(0) : '无解') : '—');
    var abCls = lay.balanced ? 'key' : (ab && ab.balanced ? 'key' : 'warn');
    var abBeta = ab ? (ab.beta / DEG).toFixed(2) : '—';
    var abRes = ab ? ab.residual.toFixed(0) : '0';
    section('整车静平衡', eqNote, [
      ['前轴重力 W', (Wtot / 1000).toFixed(2), 'kN'],
      ['重力加速度 g', '9.807', 'm/s²'],
      ['重心高度 h', state.params.hcg.toFixed(0), 'mm'],
      ['垂向合力 ΣFz', (vsum / 1000).toFixed(3), 'kN', vertWarn],
      ['重力侧倾力矩', lay.Mgrav.toFixed(0), 'N·m'],
      ['悬架支承力矩', lay.Msusp.toFixed(0), 'N·m'],
      ['前轴离心力 F_lat', (lay.Flat / 1000).toFixed(2), 'kN'],
      ['离心侧倾力矩', lay.Mlat.toFixed(0), 'N·m'],
      ['当前残余力矩 M_need', lay.Mext.toFixed(0), 'N·m', Math.abs(lay.Mext) < BAL_TOL_M ? 'key' : 'warn'],
      ['平衡梁附加力矩 ΔM_beam', abVal, 'N·m', abCls],
      ['调平梁角 β_eq', abBeta, '°'],
      ['作动器总保持力矩', ab ? ab.Mact.toFixed(0) : '—', 'N·m'],
      ['调平后残余', abRes, 'N·m'],
      ['调平后垂向残差', ab ? ab.vertError.toFixed(0) : '0', 'N'],
      ['侧倾平衡状态', lay.balanced
        ? '平衡（残余 ' + Math.abs(lay.Mext).toFixed(1) + ' N·m，容差 ±' + BAL_TOL_M + '）'
        : '未平衡（需 ' + (lay.Mext > 0 ? '+' : '') + lay.Mext.toFixed(1) + ' N·m，容差 ±' + BAL_TOL_M + '）',
        '', lay.balanced ? '' : 'warn'],
      ['等效侧向加速度', lay.ayEq.toFixed(3), 'g']
    ]);

    var fyL = lay.left.FyGround || 0, fyR = lay.right.FyGround || 0;
    var fL = Math.abs(fyL), fR = Math.abs(fyR);
    var muL = lay.left.FzGround ? fL / lay.left.FzGround : 0;
    var muR = lay.right.FzGround ? fR / lay.right.FzGround : 0;
    var fySum = fyL + fyR;
    var fyTarget = -lay.FlatTarget;
    var fyErr = fySum - fyTarget;
    var yawM = (lay.left.CP.x * fyL + lay.right.CP.x * fyR) / 1000;
    section('横向受力（地面摩擦）', 'LATERAL', [
      ['分配模型', '等 μ（Fy ∝ Fz，等价同侧偏角）', '', 'key'],
      ['侧向加速度 ay（输入）', (state.params.ay || 0).toFixed(2), 'g', 'key'],
      ['前轴离心力 F_lat = W·ay', (lay.FlatTarget / 1000).toFixed(2), 'kN'],
      ['ΣFy 实际 / 目标', (fySum / 1000).toFixed(2) + ' / ' + (fyTarget / 1000).toFixed(2), 'kN', Math.abs(fyErr) < 1 ? 'key' : 'warn'],
      ['ΣFy 残差', fyErr.toFixed(1), 'N', Math.abs(fyErr) < 1 ? '' : 'warn'],
      ['左轮摩擦 Fy_L', (fyL / 1000).toFixed(2), 'kN'],
      ['右轮摩擦 Fy_R', (fyR / 1000).toFixed(2), 'kN'],
      ['左轮附着率 μ_L（输出）', muL.toFixed(2), ''],
      ['右轮附着率 μ_R（输出）', muR.toFixed(2), ''],
      ['前轴横摆力矩', yawM.toFixed(0), 'N·m']
    ]);
    html += '<div class="joint-note">μ 不是输入，而是 μ_i = |Fy_i|/Fz_i 的输出；ay 是侧向加速度输入。' +
      '整车力平衡只决定 Fy_L+Fy_R = −F_lat；左右分配还需一个闭合假设。当前用“等 μ/同侧偏角”，' +
      '若要做横摆力矩平衡，需要后轴/轴距/后轴侧向力数据。</div>';

    section('平衡梁（力矩平衡）', 'BEAM', [
      ['状态', state.beamLocked ? '锁止（等效普通双 A 臂）' : '自由（左右互联）', '', 'key'],
      ['梁角 β（相对车身）', (lay.beam.beta / DEG).toFixed(2), '°'],
      ['弹簧力 左 / 右', (lay.left.springForce / 1000).toFixed(2) + ' / ' + (lay.right.springForce / 1000).toFixed(2), 'kN', 'key'],
      ['M_L 左弹簧力矩', lay.beam.ML.toFixed(0), 'N·m'],
      ['M_R 右弹簧力矩', lay.beam.MR.toFixed(0), 'N·m'],
      ['弹簧合力矩 ΣM', lay.beam.Msum.toFixed(0), 'N·m', 'key'],
      ['枢轴约束力矩', (-lay.beam.Msum).toFixed(0), 'N·m'],
      ['调平附加力矩 ΔM（对梁）', abVal, 'N·m', abCls],
      ['弹簧长度 左 / 右', lay.left.springLen.toFixed(1) + ' / ' + lay.right.springLen.toFixed(1), 'mm']
    ]);
    html += '<div class="joint-note">ΔM_beam：相对当前平衡梁状态（锁止/自由），为把残余力矩 M_need 调到 0 还需额外施加在梁上的力矩（逆时针为正，对梁）；' +
      '作动器总保持力矩 = −ΣM_spring(β_eq)。它通过改变左右弹簧长度/轮荷分配来调平。M_need 是当前姿态下仍缺的整车侧倾力矩。</div>';

    /* 左右对比 */
    html += '<div class="res-card"><div class="res-title"><span>左右轮对比</span><em>LEFT / RIGHT</em></div>' +
      '<div class="duo-head"><span></span><b>左</b><b>右</b></div>';
    var duo = function (label, a, b, cls) {
      html += '<div class="duo-row"><span>' + label + '</span><b class="' + (cls || '') + '">' + a +
        '</b><b class="' + (cls || '') + '">' + b + '</b></div>';
    };
    duo('行程', state.derived.L.toFixed(1) + ' mm', state.derived.R.toFixed(1) + ' mm');
    duo('轮荷', (lay.left.FzGround / 1000).toFixed(2) + ' kN', (lay.right.FzGround / 1000).toFixed(2) + ' kN', 'key');
    duo('地面摩擦 Fy', (Math.abs(lay.left.FyGround || 0) / 1000).toFixed(2) + ' kN',
      (Math.abs(lay.right.FyGround || 0) / 1000).toFixed(2) + ' kN', 'key');
    duo('附着率 μ', (lay.left.FzGround ? Math.abs(lay.left.FyGround || 0) / lay.left.FzGround : 0).toFixed(2),
      (lay.right.FzGround ? Math.abs(lay.right.FyGround || 0) / lay.right.FzGround : 0).toFixed(2));
    duo('外倾角（地面）', lay.left.camberGround.toFixed(2) + '°', lay.right.camberGround.toFixed(2) + '°', 'key');
    duo('半轮距变化', signed(lay.left.halfTrack, 1) + ' mm', signed(lay.right.halfTrack, 1) + ' mm');
    duo('弹簧力', (lay.left.f ? lay.left.f.magSpring / 1000 : 0).toFixed(2) + ' kN',
      (lay.right.f ? lay.right.f.magSpring / 1000 : 0).toFixed(2) + ' kN', 'key');
    duo('下球头合力', (lay.left.f ? lay.left.f.magLower / 1000 : 0).toFixed(2) + ' kN',
      (lay.right.f ? lay.right.f.magLower / 1000 : 0).toFixed(2) + ' kN');
    duo('上臂力', (lay.left.f ? lay.left.f.magUpper / 1000 : 0).toFixed(2) + ' kN',
      (lay.right.f ? lay.right.f.magUpper / 1000 : 0).toFixed(2) + ' kN');
    duo('瞬时传动比', evL.MR.toFixed(3), evR.MR.toFixed(3));
    duo('轮效率', evL.wheelRate.toFixed(1) + ' N/mm', evR.wheelRate.toFixed(1) + ' N/mm', 'key');
    html += '</div>';

    /* 关键连接点载荷 */
    var jr = function (label, f, mm) {
      html += '<div class="joint-row"><span>' + label + '</span><b>' + (f.x / 1000).toFixed(2) +
        '</b><b>' + (f.y / 1000).toFixed(2) + '</b><b>' + (mm / 1000).toFixed(1) + '</b></div>';
    };
    html += '<div class="res-card"><div class="res-title"><span>关键连接点载荷</span><em>BODY FRAME · kN / N·m</em></div>' +
      '<div class="joint-head"><span>点</span><b>Fx</b><b>Fy</b><b>M</b></div>';
    [['左', lay.left], ['右', lay.right]].forEach(function (pair) {
      var s = pair[1], b = s.body;
      if (!b) return;
      html += '<div class="joint-sub">' + pair[0] + '侧</div>';
      var A = { x: -b.RA.x, y: -b.RA.y };
      var B = { x: -b.Fu * b.eU.x, y: -b.Fu * b.eU.y };
      var D = { x: b.Fu * b.eU.x, y: b.Fu * b.eU.y };
      var S = { x: b.Fs * b.eS.x, y: b.Fs * b.eS.y };
      var P = { x: -b.Fs * b.eS.x, y: -b.Fs * b.eS.y };
      var rCS = { x: s.bg.C.x - s.bg.S.x, y: s.bg.C.y - s.bg.S.y };
      var MS = rCS.x * (-b.FC.y) - rCS.y * (-b.FC.x);
      var scrub = (s.ev && s.ev.scrub) || 0;
      var MK = (s.FzGround || 0) * (s.mirror ? -scrub : scrub);
      jr('A 下臂内点', A, 0);
      jr('B 上臂内点', B, 0);
      jr('C 下球头', b.FC, 0);
      jr('D 上球头', D, 0);
      jr('S 弹簧下座', S, MS);
      jr('P 弹簧上座', P, 0);
      jr('CP 接地点', b.Fext, MK);
    });
    var bl = lay.left.body, br = lay.right.body;
    if (bl && br) {
      var FPL = { x: -bl.Fs * bl.eS.x, y: -bl.Fs * bl.eS.y };
      var FPR = { x: -br.Fs * br.eS.x, y: -br.Fs * br.eS.y };
      var RP = { x: FPL.x + FPR.x, y: FPL.y + FPR.y };
      var rPL = { x: lay.beam.PL.x - lay.beam.pivot.x, y: lay.beam.PL.y - lay.beam.pivot.y };
      var rPR = { x: lay.beam.PR.x - lay.beam.pivot.x, y: lay.beam.PR.y - lay.beam.pivot.y };
      var MP = (rPL.x * FPL.y - rPL.y * FPL.x) + (rPR.x * FPR.y - rPR.y * FPR.x);
      html += '<div class="joint-sub">平衡梁枢轴（梁对车身）</div>';
      jr('枢轴', RP, MP);
    }
    html += '<div class="joint-note">Fx/Fy 为对构件的作用力（车身系，x 向右为正）；M 绕销轴，逆时针为正。</div></div>';

    section('静态 / 几何', 'DESIGN', [
      ['下臂长 L₁', m.L1.toFixed(1), 'mm'],
      ['上臂长 L₂', m.L2.toFixed(1), 'mm'],
      ['主销长 LK', m.LK.toFixed(1), 'mm'],
      ['主销内倾 KPI（对地）', ((Math.atan2(lay.right.u.y, lay.right.u.x) / DEG) - 90).toFixed(2), '°'],
      ['主销内倾（设计）', ((lay.right.pose.alpha / DEG) - 90).toFixed(2), '°'],
      ['磨胎半径（右）', evR.scrub.toFixed(1), 'mm'],
      ['瞬心 IC', evR.ic ? evR.ic.x.toFixed(0) + ' , ' + evR.ic.y.toFixed(0) : '∞ 平行', 'mm'],
      ['摆臂长', evR.swingArm ? evR.swingArm.toFixed(0) : '∞', 'mm'],
      ['轮跳固有频率', evR.freq.toFixed(2), 'Hz'],
      ['阻尼比', evR.zeta.toFixed(2), '']
    ]);

    var resMax = Math.max(lay.left.f ? lay.left.f.residual : 0, lay.right.f ? lay.right.f.residual : 0);
    html += '<div class="res-card"><div class="res-title"><span>平衡校核</span><em>RESIDUAL</em></div>' +
      '<div class="kv"><span>静力残差（大值）</span><b>' + (resMax < 1 ? '&lt; 1' : resMax.toExponential(1)) + '<span class="u">N·mm</span></b></div>' +
      '<div class="kv"><span>几何可达</span><b>' + (m.reachable ? '是' : '静态高度受限于几何') + '</b></div></div>';

    host.innerHTML = html;

    $('valCamber').textContent = evR.camber.toFixed(2) + '°';
    $('valTrack').textContent = signed(lay.right.halfTrack, 1) + ' mm';
    $('valSpring').textContent = (lay.right.f ? lay.right.f.magSpring / 1000 : 0).toFixed(2) + ' kN';
  }

  /* ------------------------------------------------------------------ */
  /* 渲染调度                                                            */
  /* ------------------------------------------------------------------ */

  function renderAll() {
    state.vehicleAnalysis = analyzeVehicle(state.layout);
    renderScene();
    renderHud();
    renderCharts();
    renderResults();
    renderDetails();
    renderFBD();
    renderWheelFBD();
    renderChassisFBD();
    renderVehicleFBD();
    renderVehicleSummary();
    renderDynamics();
  }

  var rafPending = false;
  function scheduleRebuild() {
    if (rafPending) return;
    rafPending = true;
    requestAnimationFrame(function () {
      rafPending = false;
      rebuild();
      renderAll();
    });
  }

  /* ------------------------------------------------------------------ */
  /* 交互                                                                */
  /* ------------------------------------------------------------------ */

  function syncTravelUI() {
    $('travelL').value = state.travelL;
    $('travelR').value = state.travelR;
    $('travelLOut').textContent = (state.travelL > 0 ? '+' : '') + state.travelL + ' mm';
    $('travelROut').textContent = (state.travelR > 0 ? '+' : '') + state.travelR + ' mm';
    $('rollAngle').value = state.rollAngle;
    $('rollOut').textContent = state.rollAngle.toFixed(1) + '°';
    syncDerivedUI();
  }

  function syncDerivedUI() {
    var d = state.derived || { L: 0, R: 0 };
    var el = $('derivedTravel');
    if (el) {
      var fsTxt = '';
      if (state.layout) {
        fsTxt = ' · 弹簧 ' + (Math.max(0, state.layout.left.springForce) / 1000).toFixed(2) +
          ' / ' + (Math.max(0, state.layout.right.springForce) / 1000).toFixed(2) + ' kN';
      }
      el.textContent = '左 ' + (d.L >= 0 ? '+' : '') + d.L.toFixed(1) +
        ' / 右 ' + (d.R >= 0 ? '+' : '') + d.R.toFixed(1) + ' mm' + fsTxt +
        ' · 需补充 ' + (state.layout ? state.layout.Mext.toFixed(0) : '—') + ' N·m' +
        (state.layout && !state.layout.balanced
          ? ' · 梁附加 ' + (state.activeBeam && state.activeBeam.balanced ? state.activeBeam.Mextra.toFixed(0) : '—') + ' N·m'
          : ' · 已平衡') +
        (state.controlMode === 'roll' ? (state.layout && state.layout.solved ? ' · 垂向平衡' : ' · 垂向未平衡') : ' · 运动学') +
        (state.layout && Math.min(state.layout.left.FzGround || 0, state.layout.right.FzGround || 0) < 1 ? ' · 单轮卸载' : '');
    }
    if (el) {
      el.title = '拖动侧倾角观察力矩平衡；绿线为该 ay 下的平衡侧倾角';
    }
  }

  function setTravel(side, v, sync) {
    v = clamp(Math.round(v), -80, 80);
    if (side === 'L') state.travelL = v; else state.travelR = v;
    if (sync) {
      if (state.mode === 'same') {
        if (side === 'L') state.travelR = v; else state.travelL = v;
      } else if (state.mode === 'opposite') {
        if (side === 'L') state.travelR = -v; else state.travelL = -v;
      }
    }
    syncTravelUI();
    refresh();
    renderAll();
  }

  function bind() {
    Array.prototype.forEach.call(document.querySelectorAll('.panel-tabs .tab'), function (btn) {
      btn.addEventListener('click', function () {
        var pane = btn.dataset.pane;
        Array.prototype.forEach.call(document.querySelectorAll('.panel-tabs .tab'), function (x) {
          x.classList.toggle('on', x === btn);
        });
        $('paneParams').hidden = pane !== 'params';
        $('paneResults').hidden = pane !== 'results';
        $('paneDetails').hidden = pane !== 'details';
        if (pane === 'details') {
          state.show.levers = true;
          $('tgLevers').checked = true;
          renderScene();
        }
      });
    });

    $('travelL').addEventListener('input', function () { setTravel('L', +this.value, true); });
    $('travelR').addEventListener('input', function () { setTravel('R', +this.value, true); });

    $('rollAngle').addEventListener('input', function () {
      state.rollAngle = +this.value;
      $('rollOut').textContent = state.rollAngle.toFixed(1) + '°';
      refresh();
      renderAll();
    });

    $('ctrlSeg').addEventListener('click', function (e) {
      var b = e.target.closest('button[data-ctrl]');
      if (!b) return;
      state.controlMode = b.dataset.ctrl;
      Array.prototype.forEach.call(this.querySelectorAll('button'), function (x) {
        x.classList.toggle('on', x === b);
      });
      $('travelCtl').hidden = state.controlMode !== 'travel';
      $('rollCtl').hidden = state.controlMode !== 'roll';
      refresh();
      renderAll();
    });

    $('modeSeg').addEventListener('click', function (e) {
      var b = e.target.closest('button[data-mode]');
      if (!b) return;
      state.mode = b.dataset.mode;
      Array.prototype.forEach.call(this.querySelectorAll('button'), function (x) {
        x.classList.toggle('on', x === b);
      });
      if (state.mode === 'same') state.travelR = state.travelL;
      else if (state.mode === 'opposite') state.travelR = -state.travelL;
      syncTravelUI();
      refresh();
      renderAll();
    });

    var tg = function (id, key) {
      $(id).addEventListener('change', function () {
        state.show[key] = this.checked;
        renderScene();
      });
    };
    tg('tgForces', 'forces');
    tg('tgLabels', 'labels');
    tg('tgIC', 'ic');
    tg('tgGhost', 'ghost');
    tg('tgLevers', 'levers');

    $('tgBeam').addEventListener('change', function () {
      state.beamLocked = this.checked;
        refresh();
      renderAll();
    });

    var preset = $('preset');
    Object.keys(Core.PRESETS).forEach(function (k) {
      var o = document.createElement('option');
      o.value = k;
      o.textContent = Core.PRESETS[k].label;
      preset.appendChild(o);
    });
    preset.value = state.preset;
    preset.addEventListener('change', function () {
      state.preset = preset.value;
      state.params = Core.presetParams(preset.value);
      saveParams();
      state.travelL = 0; state.travelR = 0;
      syncTravelUI();
      syncInputs();
      rebuild();
      renderAll();
    });

    $('btnReset').addEventListener('click', function () {
      try { localStorage.removeItem(STORAGE_KEY); } catch (e) { /* ignore */ }
      state.params = Core.defaultParams();
      state.preset = 'street';
      preset.value = 'street';
      state.travelL = 0; state.travelR = 0;
      state.mode = 'opposite';
      Array.prototype.forEach.call($('modeSeg').querySelectorAll('button'), function (x) {
        x.classList.toggle('on', x.dataset.mode === 'opposite');
      });
      syncTravelUI();
      syncInputs();
      rebuild();
      renderAll();
    });

    var host = $('paramGroups');
    host.addEventListener('input', function (e) {
      var inp = e.target;
      if (!inp.dataset || !inp.dataset.key) return;
      var v = parseFloat(String(inp.value).replace(/,/g, ''));
      if (!isFinite(v)) return;
      setPath(state.params, inp.dataset.key, v / (+inp.dataset.scale || 1));
      scheduleSave();
      scheduleRebuild();
    });
    host.addEventListener('change', function (e) {
      var inp = e.target;
      if (!inp.dataset || !inp.dataset.key) return;
      var v = parseFloat(String(inp.value).replace(/,/g, ''));
      var dec = +inp.dataset.dec;
      if (!isFinite(v)) {
        inp.value = (getPath(state.params, inp.dataset.key) * (+inp.dataset.scale || 1)).toFixed(dec);
        return;
      }
      /* 不再静默夹到 min/max：用户输入什么就保存什么；几何不合理时由模型给出错误提示 */
      inp.value = v.toFixed(dec);
      setPath(state.params, inp.dataset.key, v / (+inp.dataset.scale || 1));
      saveParams();
      rebuild();
      renderAll();
    });

    $('btnCsv').addEventListener('click', exportCsv);
    $('btnPng').addEventListener('click', exportPng);

    window.addEventListener('beforeunload', saveParams);

    var resizeTimer = null;
    window.addEventListener('resize', function () {
      if (resizeTimer) clearTimeout(resizeTimer);
      resizeTimer = setTimeout(renderAll, 120);
    });
  }

  function exportCsv() {
    if (!state.model || !state.model.ok) return;
    var m = state.model, p = state.params, lay = state.layout;
    var lines = [];
    lines.push('Wishbone Front View (ground-fixed)');
    lines.push('mass_kg,' + p.mass + ',front_ratio,' + p.frontRatio.toFixed(3) +
      ',Fz_per_corner_N,' + state.Fz.toFixed(1) +
      ',travel_L_mm,' + state.travelL + ',travel_R_mm,' + state.travelR +
      ',body_roll_deg,' + (lay.phi / DEG).toFixed(3) +
      ',body_heave_mm,' + lay.ty.toFixed(2) +
      ',ay_g,' + (p.ay || 0).toFixed(3) +
      ',Flat_N,' + lay.Flat.toFixed(1) +
      ',Fy_wheel_N,' + (lay.left.FyGround || 0).toFixed(1) +
      ',Mlat_Nm,' + lay.Mlat.toFixed(1) +
      ',Mneed_Nm,' + lay.Mext.toFixed(1));
    lines.push('travel_mm,camber_deg,halfTrack_mm,springLen_mm,springForce_N,MR,wheelRate_N_per_mm');
    state.sweep.forEach(function (s) {
      var ev = m.evaluate(s.travel, { Fz: state.Fz, Fy: wheelFy(), unsprungMass: p.unsprungMass || 0, armMass: p.armMass || 0 });
      lines.push([s.travel.toFixed(0), s.camber.toFixed(3), s.halfTrack.toFixed(2),
        s.springLen.toFixed(2), s.springForce.toFixed(1), ev.MR.toFixed(4), ev.wheelRate.toFixed(2)].join(','));
    });
    var blob = new Blob(['\ufeff' + lines.join('\n')], { type: 'text/csv;charset=utf-8' });
    var a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'wishbone_two_side.csv';
    a.click();
    setTimeout(function () { URL.revokeObjectURL(a.href); }, 1000);
  }

  function exportPng() {
    var a = document.createElement('a');
    a.href = $('scene').toDataURL('image/png');
    a.download = 'wishbone_front_two_side.png';
    a.click();
  }

  /* ------------------------------------------------------------------ */
  /* 启动                                                                */
  /* ------------------------------------------------------------------ */

  /* 调试/自动测试钩子（本地单页，无外部影响） */
  window.__WB = {
    state: state,
    rebuild: rebuild,
    refresh: refresh,
    renderAll: renderAll,
    computeRollLayout: computeRollLayout,
    solveActiveBeam: solveActiveBeam,
    analyzeVehicle: analyzeVehicle,
    vehicleForceBalance: vehicleForceBalance,
    massModel: massModel,
    solveCornerLoad: solveCornerLoad,
    beamPoints: beamPoints,
    travelFor: travelFor,
    kinLayout: kinLayout,
    computeDynamics: computeDynamics,
    dynAt: function (ty, phi, beta, qd) {
      var lay = state.layout;
      if (!lay) return null;
      var fake = {
        ty: ty, phi: phi, beam: { beta: beta },
        left: { FyGround: lay.left.FyGround }, right: { FyGround: lay.right.FyGround }
      };
      return computeDynamics(fake, { balanced: false }, qd);
    }
  };

  buildInputs();
  bind();
  syncTravelUI();
  rebuild();
  requestAnimationFrame(function () {
    renderAll();
  });
})();
