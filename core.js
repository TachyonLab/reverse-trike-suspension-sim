/*
 * Wishbone Analyzer — 双A臂悬架前视运动学 + 准静态受力核心模型
 * ---------------------------------------------------------------
 * 坐标系: x 向车外侧为正, y 向上为正, 地面 y = 0, 单位 mm / N / rad
 * 简化假设:
 *   1. 仅前视二维平面, 忽略主销后倾 / 转向拉杆
 *   2. 上、下 A 臂视为刚性连杆; 上臂为二力杆
 *   3. 轮心位于主销轴线上 (dW 控制), 外倾角随立轴转角线性变化
 *   4. 静力平衡, 不含惯性力 / 阻尼瞬态
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.WBCore = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  var DEG = Math.PI / 180;
  var G = 9.80665;

  function sub(a, b) { return { x: a.x - b.x, y: a.y - b.y }; }
  function add(a, b) { return { x: a.x + b.x, y: a.y + b.y }; }
  function mul(a, s) { return { x: a.x * s, y: a.y * s }; }
  function cross(a, b) { return a.x * b.y - a.y * b.x; }
  function dist(a, b) { return Math.hypot(a.x - b.x, a.y - b.y); }
  function unit(a) { var l = Math.hypot(a.x, a.y) || 1e-12; return { x: a.x / l, y: a.y / l }; }
  function clone(o) { return JSON.parse(JSON.stringify(o)); }
  function clamp(v, a, b) { return Math.min(b, Math.max(a, v)); }

  function circleIntersect(p1, r1, p2, r2) {
    var d = dist(p1, p2);
    if (d < 1e-9) return [];
    if (d > r1 + r2 + 1e-7 || d < Math.abs(r1 - r2) - 1e-7) return [];
    var a = (r1 * r1 - r2 * r2 + d * d) / (2 * d);
    var h = Math.sqrt(Math.max(0, r1 * r1 - a * a));
    var ex = unit(sub(p2, p1));
    var base = add(p1, mul(ex, a));
    var perp = { x: -ex.y, y: ex.x };
    return [add(base, mul(perp, h)), sub(base, mul(perp, h))];
  }

  function lineIntersect(a1, a2, b1, b2) {
    var d1 = sub(a2, a1), d2 = sub(b2, b1);
    var den = cross(d1, d2);
    if (Math.abs(den) < 1e-9) return null;
    var t = cross(sub(b1, a1), d2) / den;
    return { x: a1.x + t * d1.x, y: a1.y + t * d1.y };
  }

  /* ------------------------------------------------------------------ */
  /* 默认参数 & 预设                                                     */
  /* ------------------------------------------------------------------ */

  function defaultParams() {
    return {
      /* 整车 / 工况 */
      mass: 150,           // 整车质量 kg
      frontRatio: 0.55,    // 前轴荷比
      hcg: 520,            // 重心高度 mm
      ay: 0.10,            // 侧向加速度 (g)，正 = 离心力向右
      extraFz: 0,          // 附加垂向载荷 N (载荷转移)
      Fy: 0,               // 接触斑侧向力 N (向外为正)
      damping: 3.5,        // 阻尼系数 N·s/mm
      rollInertia: 30.0,   // 簧上质量绕自身质心的侧倾惯量 kg·m²（动力学用）
      rollRate0: 0,        // 初始侧倾角速度 deg/s（默认 0 = 释放瞬间）
      /* 动力学质量分布（前视多体模型，每个前轮） */
      massModelVersion: 2,   // 质量模型版本（2 = 默认忽略轮边/连杆质量）
      unsprungMass: 0,     // 单个轮边非簧载质量 kg（简化模型默认 0）
      unsprungInertia: 0,  // 非簧载质量绕轮心的转动惯量 kg·m²
      armMass: 0,          // 单根 A 臂质量 kg（共 4 根）
      beamMass: 0,         // 平衡梁质量 kg（质心在枢轴）
      /* 轮胎 / 车轮 */
      R: 330,              // 轮胎半径 mm
      tireW: 235,          // 轮胎宽度 mm
      dW: 155,             // 下球头 -> 轮心 沿主销距离 mm
      spindle: 35,         // 轮心相对主销轴线的横向偏距 mm
      camber0: -0.5,       // 静态外倾角 deg (正=车轮上端外倾)
      /* 连杆 / 平衡梁参数（app 会据此重算 C0/D0/springTop） */
      L1: 300,             // 下臂长 mm
      theta1: 2.60,        // 下臂设计角 deg
      L2: 270,             // 上臂长 mm
      theta2: 4.90,        // 上臂设计角 deg
      beamLength: 225,     // 平衡梁全长 mm
      beamY: 510,          // 平衡梁枢轴高度 mm
      springPos: 165,      // 弹簧下支点距 A 的距离 mm
      /* 硬点 (mm) */
      A: { x: 60, y: 190 },    // 下臂车身铰点
      B: { x: 85, y: 318 },    // 上臂车身铰点
      C0: { x: 359.7, y: 203.6 }, // 下球头 (设计位置)
      D0: { x: 354.0, y: 341.1 }, // 上球头 (设计位置)
      /* 弹簧 / 减振器 */
      springFrac: 0.55,        // 下臂上的安装位置 (0=A, 1=C)
      springTop: { x: 112.5, y: 510 }, // 车身侧上安装点
      springRate: 31.5         // 弹簧刚度 N/mm
    };
  }

  var PRESETS = {
    street: { label: '街道舒适', patch: {} },
    sport: {
      label: '运动调校',
      patch: { springRate: 120, camber0: -1.4, beamY: 630, damping: 4.2 }
    },
    race: {
      label: '赛道低趴',
      patch: { springRate: 165, camber0: -3.0, R: 320, tireW: 265, dW: 150, spindle: 30, beamY: 615, damping: 6.0 }
    },
    offroad: {
      label: '越野长行程',
      patch: { springRate: 78, camber0: 0.4, R: 385, tireW: 265, dW: 170, spindle: 45, beamY: 715, damping: 3.0 }
    }
  };

  function presetParams(key) {
    var base = defaultParams();
    var pr = PRESETS[key];
    if (!pr) return base;
    var patch = clone(pr.patch);
    Object.keys(patch).forEach(function (k) {
      if (patch[k] && typeof patch[k] === 'object' && !Array.isArray(patch[k])) {
        base[k] = Object.assign({}, base[k], patch[k]);
      } else base[k] = patch[k];
    });
    return base;
  }

  /* ------------------------------------------------------------------ */
  /* 模型                                                               */
  /* ------------------------------------------------------------------ */

  function createModel(input) {
    var p = clone(input);
    var L1 = dist(p.C0, p.A);
    var L2 = dist(p.D0, p.B);
    var LK = dist(p.D0, p.C0);
    var theta0 = Math.atan2(p.C0.y - p.A.y, p.C0.x - p.A.x);

    if (L1 < 20 || L2 < 20 || LK < 20) {
      return { ok: false, error: '几何参数无效：连杆长度过小，请检查硬点坐标。' };
    }

    var alpha0 = Math.atan2(p.D0.y - p.C0.y, p.D0.x - p.C0.x);
    var camber0 = p.camber0 * DEG;
    var R = p.R;
    var table = [];
    var staticPose = null;

    function makePose(theta, refD) {
      var C = { x: p.A.x + L1 * Math.cos(theta), y: p.A.y + L1 * Math.sin(theta) };
      var cands = circleIntersect(p.B, L2, C, LK);
      if (!cands.length) return null;
      var D = cands[0];
      if (cands.length === 2) {
        var ref = refD || { x: p.D0.x, y: p.D0.y };
        D = dist(cands[0], ref) <= dist(cands[1], ref) ? cands[0] : cands[1];
      }
      var u = unit(sub(D, C));
      var n = { x: u.y, y: -u.x };              // 主销法向 (指向车外)
      var W = { x: C.x + u.x * p.dW + n.x * p.spindle, y: C.y + u.y * p.dW + n.y * p.spindle };
      var alpha = Math.atan2(u.y, u.x);
      var gamma = camber0 - (alpha - alpha0);
      var v = { x: Math.sin(gamma), y: Math.cos(gamma) };
      var CP = { x: W.x - R * v.x, y: W.y - R * v.y };
      var S = add(p.A, mul(sub(C, p.A), p.springFrac));
      return {
        theta: theta, C: C, D: D, W: W, CP: CP, u: u,
        alpha: alpha, gamma: gamma, v: v, S: S,
        springLen: dist(S, p.springTop), wheelY: W.y
      };
    }

    function buildTable() {
      var step = 0.15 * DEG, N = 320;
      var center = makePose(theta0, { x: p.D0.x, y: p.D0.y });
      if (!center) return null;
      var out = [center];
      var ref = center.D, k, ps;
      for (k = 1; k <= N; k++) {
        ps = makePose(theta0 + k * step, ref);
        if (!ps) break;
        out.push(ps); ref = ps.D;
      }
      ref = center.D;
      var back = [];
      for (k = 1; k <= N; k++) {
        ps = makePose(theta0 - k * step, ref);
        if (!ps) break;
        back.push(ps); ref = ps.D;
      }
      return back.reverse().concat(out);
    }

    function findStatic(tab) {
      var bi = 0, bd = Infinity, i;
      for (i = 0; i < tab.length; i++) {
        var d = Math.abs(tab[i].W.y - R);
        if (d < bd) { bd = d; bi = i; }
      }
      for (i = bi - 1; i <= bi; i++) {
        if (i < 0 || i + 1 >= tab.length) continue;
        var a = tab[i], b = tab[i + 1];
        var fa = a.W.y - R, fb = b.W.y - R;
        if (fa * fb <= 0) {
          var t = Math.abs(fa - fb) < 1e-12 ? 0 : fa / (fa - fb);
          return { theta: a.theta + (b.theta - a.theta) * t, ref: a.D, reachable: true };
        }
      }
      return { theta: tab[bi].theta, ref: tab[bi].D, reachable: bd < 1.0 };
    }

    table = buildTable();
    if (!table || table.length < 5) {
      return { ok: false, error: '几何无解：A/B/C/D 硬点无法组成有效四连杆。' };
    }
    var st = findStatic(table);
    staticPose = makePose(st.theta, st.ref);
    if (!staticPose) return { ok: false, error: '静态位置求解失败。' };
    alpha0 = staticPose.alpha;
    table = buildTable();
    st = findStatic(table);
    staticPose = makePose(st.theta, st.ref);

    function poseAt(travel) {
      var target = R + travel;
      var best = null, bestD = Infinity, i;
      for (i = 0; i < table.length - 1; i++) {
        var a = table[i], b = table[i + 1];
        var fa = a.W.y - target, fb = b.W.y - target;
        if (fa * fb <= 0) {
          var t = Math.abs(fa - fb) < 1e-12 ? 0 : fa / (fa - fb);
          var th = a.theta + (b.theta - a.theta) * t;
          var dd = Math.abs(th - staticPose.theta);
          if (dd < bestD) { bestD = dd; best = { theta: th, ref: a.D }; }
        }
      }
      if (!best) {
        var end = target > table[table.length - 1].W.y ? table[table.length - 1] : table[0];
        best = { theta: end.theta, ref: end.D };
      }
      var ps = makePose(best.theta, best.ref);
      if (!ps) ps = makePose(staticPose.theta, staticPose.D);
      ps.limited = Math.abs(ps.W.y - target) > 0.05;
      return ps;
    }

    /* ---------------- 通用静力平衡 ---------------- */
    function solveForces(g, Fext, wheelWeight, armWeight) {
      if (!g) return null;
      var eU = unit(sub(g.D, g.B));            // 上臂方向 (二力杆)
      var rD = sub(g.D, g.C);
      var rP = sub(g.CP, g.C);
      var rW = g.W ? sub(g.W, g.C) : null;

      /* 非簧载重力作用在轮心 W；地面反力在接地点 CP。
       * 二者对转向节 C 点的力矩要一起进平衡。 */
      var Ftot = { x: Fext.x, y: Fext.y };
      var momentExt = cross(rP, Fext);
      var Fw = { x: 0, y: 0 };
      if (wheelWeight && wheelWeight.mass > 0 && rW) {
        Fw = { x: 0, y: -wheelWeight.mass * G };
        Ftot.x += Fw.x; Ftot.y += Fw.y;
        momentExt += cross(rW, Fw);
      }

      /* 上 A 臂质量：按集中质量放到外球头 D（保持上臂二力杆假设） */
      var Fwu = { x: 0, y: 0 };
      if (armWeight && armWeight.upper > 0) {
        Fwu = { x: 0, y: -armWeight.upper * G };
        Ftot.x += Fwu.x; Ftot.y += Fwu.y;
        momentExt += cross(rD, Fwu);
      }

      var den = cross(rD, eU);
      if (Math.abs(den) < 1e-6) return null;
      var Fu = -momentExt / den;                // 上臂力 (沿 eU)
      var FC = {                                 // 下球头对转向节的作用力
        x: -Ftot.x - Fu * eU.x,
        y: -Ftot.y - Fu * eU.y
      };

      var eS = unit(sub(g.S, g.P));              // 弹簧->下臂方向 (压缩为正)
      var rC = sub(g.C, g.A);
      var rS = sub(g.S, g.A);
      var rCG = mul(sub(g.C, g.A), 0.5);         // 下臂质心（A-C 中点）
      var Fwl = { x: 0, y: 0 };
      if (armWeight && armWeight.lower > 0) Fwl = { x: 0, y: -armWeight.lower * G };
      var den2 = cross(rS, eS);
      if (Math.abs(den2) < 1e-6) return null;
      var Fs = -(cross(rC, { x: -FC.x, y: -FC.y }) + cross(rCG, Fwl)) / den2;
      var RA = { x: FC.x - Fs * eS.x - Fwl.x, y: FC.y - Fs * eS.y - Fwl.y };

      var resU = {
        x: FC.x + Fu * eU.x + Ftot.x,
        y: FC.y + Fu * eU.y + Ftot.y
      };
      var momU = cross(rD, mul(eU, Fu)) + momentExt;
      var resL = {
        x: RA.x - FC.x + Fs * eS.x,
        y: RA.y - FC.y + Fs * eS.y
      };
      var momL = cross(rC, { x: -FC.x, y: -FC.y }) + cross(rS, mul(eS, Fs)) + cross(rCG, Fwl);

      return {
        Fu: Fu, FC: FC, Fs: Fs, RA: RA, eU: eU, eS: eS, Fext: Fext,
        FextTotal: Ftot, Fw: Fw, Fwu: Fwu, Fwl: Fwl,
        magUpper: Math.abs(Fu), magLower: Math.hypot(FC.x, FC.y),
        magSpring: Math.abs(Fs), magRA: Math.hypot(RA.x, RA.y),
        residual: Math.hypot(resU.x, resU.y) + Math.hypot(resL.x, resL.y) + Math.abs(momU) + Math.abs(momL)
      };
    }

    function forces(pose, Fz, Fy, unsprungMass, armMass) {
      if (!pose) return null;
      return solveForces({
        A: p.A, B: p.B, C: pose.C, D: pose.D,
        CP: pose.CP, W: pose.W, S: pose.S, P: p.springTop
      }, { x: Fy, y: Fz }, unsprungMass ? { mass: unsprungMass } : null, armMass ? { lower: armMass, upper: armMass } : null);
    }

    function evaluate(travel, opts) {
      opts = opts || {};
      var Fz = opts.Fz != null ? opts.Fz : 0;
      var Fy = opts.Fy != null ? opts.Fy : 0;
      var pose = poseAt(travel);
      var f = forces(pose, Fz, Fy, opts.unsprungMass || 0, opts.armMass || 0);
      var eps = 0.5;
      var la = poseAt(travel - eps), lb = poseAt(travel + eps);
      var dLs = (lb.springLen - la.springLen) / (2 * eps);
      var MR = -dLs;
      var wheelRate = p.springRate * MR * MR;
      var ic = lineIntersect(p.A, pose.C, p.B, pose.D);
      var rcY = null, swing = null;
      if (ic) {
        var slope = (pose.CP.y - ic.y) / ((pose.CP.x - ic.x) || 1e-9);
        rcY = pose.CP.y + slope * (0 - pose.CP.x);
        swing = dist(ic, pose.CP);
      } else {
        var dir = unit(sub(pose.C, p.A));
        rcY = pose.CP.y + (dir.y / (dir.x || 1e-9)) * (0 - pose.CP.x);
      }
      var tGround = -pose.C.y / (pose.u.y || 1e-9);
      var kingX = pose.C.x + tGround * pose.u.x;
      var scrub = pose.CP.x - kingX;

      var camber = pose.gamma / DEG;
      var staticCamber = staticPose.gamma / DEG;
      var stIC = lineIntersect(p.A, staticPose.C, p.B, staticPose.D);
      var stRc = null;
      if (stIC) {
        var sl2 = (staticPose.CP.y - stIC.y) / ((staticPose.CP.x - stIC.x) || 1e-9);
        stRc = staticPose.CP.y + sl2 * (0 - staticPose.CP.x);
      } else {
        var dir2 = unit(sub(staticPose.C, p.A));
        stRc = staticPose.CP.y + (dir2.y / (dir2.x || 1e-9)) * (0 - staticPose.CP.x);
      }

      var cornerMass = p.mass * p.frontRatio / 2;
      var freq = Math.sqrt(Math.max(0, wheelRate * 1000) / Math.max(1e-6, cornerMass)) / (2 * Math.PI);
      var zeta = (p.damping * 1000) / (2 * Math.sqrt(Math.max(1e-9, wheelRate * 1000 * cornerMass)));

      return {
        travel: travel,
        pose: pose, forces: f,
        camber: camber,
        camberChange: camber - staticCamber,
        halfTrack: pose.W.x - staticPose.W.x,
        wheelY: pose.W.y,
        springLen: pose.springLen,
        springForce: f ? f.Fs : 0,
        MR: MR,
        wheelRate: wheelRate,
        kpi: (pose.alpha - Math.PI / 2) / DEG,
        scrub: scrub,
        ic: ic,
        rcY: rcY,
        staticRcY: stRc,
        swingArm: swing,
        cornerMass: cornerMass,
        cornerLoad: cornerMass * G + p.extraFz,
        freq: freq,
        zeta: zeta,
        residuals: f ? f.residual : 0
      };
    }

    function sweep(t0, t1, step, opts) {
      var out = [], n = Math.max(1, Math.round((t1 - t0) / step));
      for (var i = 0; i <= n; i++) {
        var t = t0 + i * step;
        var ps = poseAt(t);
        var f = forces(ps, opts.Fz, opts.Fy, opts.unsprungMass || 0, opts.armMass || 0);
        out.push({
          travel: t,
          camber: ps.gamma / DEG,
          halfTrack: ps.W.x - staticPose.W.x,
          springLen: ps.springLen,
          springForce: f ? f.Fs : 0
        });
      }
      return out;
    }

    return {
      ok: true,
      params: p,
      L1: L1, L2: L2, LK: LK,
      theta0: theta0,
      staticPose: staticPose,
      table: table,
      reachable: st.reachable,
      poseAt: poseAt,
      forces: forces,
      solveForces: solveForces,
      evaluate: evaluate,
      sweep: sweep,
      maxTravel: (table[table.length - 1].W.y - R) - 2
    };
  }

  return {
    DEG: DEG,
    G: G,
    defaultParams: defaultParams,
    presetParams: presetParams,
    PRESETS: PRESETS,
    createModel: createModel,
    circleIntersect: circleIntersect,
    lineIntersect: lineIntersect
  };
});
