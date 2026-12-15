// zkgvn controller v10 — old Nov v2 + Season 3 patches (MBT ammo finite, missile lockTicks 50)
// Strategy: focus fire on the lowest-HP visible contact with lead prediction,
// flow-field movement (BFS fields from objectives/spawn, computed ONCE in
// hello — never per tick), objective control with an APC doubling capture
// weight, artillery/missile support, incoming-shell dodging, contact memory
// with velocity tracking. Draft is selectable via DRAFT for A/B testing.
"use strict";

const FP = 65536;
const FULL = 4096;

// ---- configurable draft (A/B test by editing this line) ----
const DRAFT = ["drone", "mbt", "missile", "scout"]; // 4+4+3 = 11

let R = null;      // rules
let MAP = null;    // map
let SIDE = 0;
let W = 128, H = 128;
let pass = null;   // Uint8Array passable (ground units)
let flowObj = [];  // per-objective BFS distance fields (Int32Array, tiles)
let flowSpawn = null; // BFS distance field from own spawn
let spawnPt = [0, 0];
let objectives = []; // sorted by weight desc
let mem = new Map(); // enemy id -> {x,y,tick,vx,vy,kind,hpFrac}
let lockCount = new Map(); // visibility ticks per target id (diagnostic only)
let missileTarget = 0;     // id the missile carrier has been assigned consecutively
let lockNeeded = 40;      // s2: 40, s3: 50 — read from rules in hello()
let missileTicks = 0;      // consecutive ticks assigned to missileTarget while visible
let unstick = new Map();   // unit id -> tick until which to reverse
let patrolIdx = 0;

function angTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1);
}
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function tileAt(x, y) { return [Math.floor(x / FP), Math.floor(y / FP)]; }
function idx(tx, ty) { return ty * W + tx; }
function inBounds(tx, ty) { return tx >= 0 && ty >= 0 && tx < W && ty < H; }

// BFS distance field (4-connected) from a tile; -1 = unreachable.
function bfs(sx, sy) {
  const dist = new Int32Array(W * H).fill(-1);
  if (!inBounds(sx, sy)) return dist;
  const q = new Int32Array(W * H);
  let qh = 0, qt = 0;
  dist[idx(sx, sy)] = 0; q[qt++] = idx(sx, sy);
  while (qh < qt) {
    const c = q[qh++];
    const cx = c % W, cy = (c / W) | 0;
    const nd = dist[c] + 1;
    if (cx + 1 < W) { const n = c + 1; if (dist[n] < 0 && pass[n]) { dist[n] = nd; q[qt++] = n; } }
    if (cx - 1 >= 0) { const n = c - 1; if (dist[n] < 0 && pass[n]) { dist[n] = nd; q[qt++] = n; } }
    if (cy + 1 < H) { const n = c + W; if (dist[n] < 0 && pass[n]) { dist[n] = nd; q[qt++] = n; } }
    if (cy - 1 >= 0) { const n = c - W; if (dist[n] < 0 && pass[n]) { dist[n] = nd; q[qt++] = n; } }
  }
  return dist;
}

// Next waypoint (FP center) following a precomputed flow field.
// field = Int32Array BFS distances, or null for straight-line driving.
function flowStep(ux, uy, field, fly) {
  const [cx, cy] = tileAt(ux, uy);
  let best = null, bestD = Infinity;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = cx + dx, ny = cy + dy;
    if (!inBounds(nx, ny)) continue;
    if (!fly && !pass[idx(nx, ny)]) continue;
    let d;
    if (field) { d = field[idx(nx, ny)]; if (d < 0) continue; }
    else { d = Math.abs(dx) + Math.abs(dy); } // no field: handled by caller
    if (dx && dy) d += 0.41;
    if (d < bestD) { bestD = d; best = [nx, ny]; }
  }
  if (!best) return [ux, uy];
  return [best[0] * FP + FP / 2, best[1] * FP + FP / 2];
}

function passableAhead(x, y, rad) {
  const px = x + Math.cos(rad) * FP * 1.5;
  const py = y + Math.sin(rad) * FP * 1.5;
  const [tx, ty] = tileAt(px, py);
  if (!inBounds(tx, ty)) return false;
  return pass[idx(tx, ty)] === 1;
}

// Objective assignment: {x, y, field} — field is the precomputed BFS field.
function objectiveGoal(u, offset, apcAlwaysHeavy) {
  if (!objectives.length) return null;
  if (apcAlwaysHeavy) {
    const t = objectives[0];
    return { x: t.x, y: t.y, field: flowObj[0] };
  }
  for (let i = 0; i < objectives.length; i++) {
    const j = (i + offset) % objectives.length;
    const t = objectives[j];
    if (!(t.owner === SIDE && t.state === "held")) return { x: t.x, y: t.y, field: flowObj[j] };
  }
  return { x: objectives[0].x, y: objectives[0].y, field: flowObj[0] };
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const cost = DRAFT.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT.every(k => d.roster.includes(k)) ? DRAFT.slice() : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    W = MAP.width; H = MAP.height;
    pass = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) {
      const t = MAP.terrain[i];
      pass[i] = (R.terrainSpeed[t] | 0) > 0 ? 1 : 0;
    }
    const sp = MAP.spawns[SIDE];
    spawnPt = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    flowSpawn = bfs(sp[0], sp[1]);
    objectives = (h.objectives || []).slice().sort((a, b) => b.weight - a.weight);
    flowObj = objectives.map(o => {
      const [tx, ty] = tileAt(o.x, o.y);
      return bfs(tx, ty);
    });
    mem.clear(); lockCount.clear(); unstick.clear(); patrolIdx = 0; missileTarget = 0; missileTicks = 0;
    lockNeeded = (R.units.missile && R.units.missile.gun && R.units.missile.gun.lockTicks) || 40;
  },

  tick(o) {
    const now = o.tick;
    const myUnits = o.units.filter(u => u.alive);
    const ref = myUnits[0];

    // --- update contact memory with velocity ---
    const seen = new Set();
    for (const c of o.contacts) {
      seen.add(c.id);
      const prev = mem.get(c.id);
      let vx = 0, vy = 0;
      if (prev && now > prev.tick) {
        vx = Math.round((c.x - prev.x) / (now - prev.tick));
        vy = Math.round((c.y - prev.y) / (now - prev.tick));
      }
      mem.set(c.id, { x: c.x, y: c.y, tick: now, vx, vy, kind: c.kind, hpFrac: c.hpFrac });
    }
    for (const [id, m] of mem) {
      if (!seen.has(id) && now - m.tick > 400) { mem.delete(id); lockCount.delete(id); continue; }
      if (seen.has(id)) lockCount.set(id, (lockCount.get(id) || 0) + 1);
      else lockCount.delete(id);
    }

    // --- primary target: threat-weighted — kill the spotter (drone) and the
    // missile carrier first; among equals, lowest hpFrac, then nearest ---
    const THREAT = { drone: 40000, missile: 20000, scout: 5000, artillery: 8000, mbt: 0, apc: 0, engineer: 0 };
    let primary = null, primaryScore = Infinity;
    for (const c of o.contacts) {
      const d = ref ? Math.hypot(c.x - ref.x, c.y - ref.y) : 0;
      const score = c.hpFrac - (THREAT[c.kind] || 0) + d / FP;
      if (score < primaryScore) { primary = c; primaryScore = score; }
    }
    // freshest remembered position (for artillery / missile)
    let remembered = null;
    for (const m of mem.values()) {
      if (!remembered || m.tick > remembered.tick) remembered = m;
    }

    // missile lock tracking: the engine resets its lock when the assigned
    // target changes OR the target goes unseen for a tick, so mirror that.
    const lockId = primary ? primary.id : 0;
    if (lockId && lockId === missileTarget) missileTicks++;
    else { missileTarget = lockId; missileTicks = lockId ? 1 : 0; }

    const units = [];
    for (const u of myUnits) {
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const fly = !!spec.air;

      // --- dodge incoming artillery ---
      let dodge = null;
      for (const s of o.incoming || []) {
        const d = Math.hypot(s.x - u.x, s.y - u.y);
        if (d < 3.5 * FP && s.ticks <= 45) { dodge = s; break; }
      }

      // --- firing: aim at primary with lead prediction ---
      let combatTarget = null; // {x,y,vx,vy,id,kind}
      if (primary) {
        const m = mem.get(primary.id);
        combatTarget = { x: primary.x, y: primary.y, vx: m ? m.vx : 0, vy: m ? m.vy : 0, id: primary.id, kind: primary.kind };
      }
      const distTo = t => Math.hypot(t.x - u.x, t.y - u.y);

      if (u.kind === "missile" && combatTarget) {
        order.target = combatTarget.id;
        const d = distTo(combatTarget);
        const inRange = d >= spec.gun.minRange && d <= spec.gun.maxRange;
        if (missileTicks >= lockNeeded && u.reload === 0 && u.ammo > 0 && inRange) order.fire = true;
      } else if (spec.gun.mode === "direct" && combatTarget) {
        const d = distTo(combatTarget);
        if (d <= spec.gun.maxRange && spec.gun.shellSpeed > 0) {
          const flight = d / spec.gun.shellSpeed;
          const ax = Math.round(combatTarget.x + combatTarget.vx * flight);
          const ay = Math.round(combatTarget.y + combatTarget.vy * flight);
          order.aimAt = [ax, ay];
          const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, ax, ay))) <= Math.max(spec.gun.aimTolerance, 12.75);
          if (u.reload === 0 && aimed && u.ammo !== 0) order.fire = true;
        }
      } else if (spec.gun.mode === "indirect" && (combatTarget || remembered)) {
        const t = combatTarget || remembered;
        const d = distTo(t);
        if (u.ammo > 0 && u.reload === 0 && d >= spec.gun.minRange && d <= spec.gun.maxRange) {
          const flight = 40 + d / FP; // ~2 s + 0.05 s/tile in ticks
          const ax = Math.round(t.x + (t.vx || 0) * flight);
          const ay = Math.round(t.y + (t.vy || 0) * flight);
          order.fire = [ax, ay];
        }
      } else if (spec.secondary && combatTarget) {
        const d = distTo(combatTarget);
        if (u.reload2 === 0 && d <= spec.secondary.maxRange) {
          order.aimAt = [combatTarget.x, combatTarget.y];
          order.fire = true;
        }
      }

      // --- engineer abilities: smoke to break missile locks, mines on held points ---
      if (u.kind === "engineer") {
        const ch = u.charges || {};
        if ((ch.smoke | 0) > 0) {
          // threat: a visible missile carrier or drone that can spot/lock our MBTs
          let threat = false;
          for (const c of o.contacts) {
            if (c.kind !== "missile" && c.kind !== "drone") continue;
            for (const f of myUnits) {
              if (f.kind === "mbt" && Math.hypot(c.x - f.x, c.y - f.y) < 30 * FP &&
                Math.hypot(f.x - u.x, f.y - u.y) < 9 * FP) { threat = true; break; }
            }
            if (threat) break;
          }
          // or: incoming artillery near a friendly MBT close to us
          if (!threat) {
            for (const s of o.incoming || []) {
              for (const f of myUnits) {
                if (f.kind === "mbt" && Math.hypot(s.x - f.x, s.y - f.y) < 3 * FP &&
                  Math.hypot(f.x - u.x, f.y - u.y) < 9 * FP) { threat = true; break; }
              }
              if (threat) break;
            }
          }
          if (threat) order.ability = "smoke";
        }
        if (!order.ability && (ch.mine | 0) > 0) {
          // mine a held objective when no enemy is near
          let onHeld = false;
          for (const t of objectives) {
            if (t.owner === SIDE && Math.hypot(t.x - u.x, t.y - u.y) < t.radius) { onHeld = true; break; }
          }
          let enemyNear = false;
          for (const c of o.contacts) { if (Math.hypot(c.x - u.x, c.y - u.y) < 15 * FP) { enemyNear = true; break; } }
          if (onHeld && !enemyNear) order.ability = "mine";
        }
      }

      // --- movement: goal = {x, y, field|null} ---
      let goal = null;
      const awayPoint = (tx, ty, tiles) => {
        const a = angTo(tx, ty, u.x, u.y);
        const rad = (a / FULL) * 2 * Math.PI;
        return { x: u.x + Math.round(Math.cos(rad) * FP * tiles), y: u.y + Math.round(Math.sin(rad) * FP * tiles), field: null };
      };

      if (dodge && o.canMove) {
        goal = awayPoint(dodge.x, dodge.y, 4);
      } else if (u.kind === "artillery") {
        if (u.ammo <= 2) {
          const dHome = Math.hypot(spawnPt[0] - u.x, spawnPt[1] - u.y);
          goal = dHome > 2.5 * FP ? { x: spawnPt[0], y: spawnPt[1], field: flowSpawn } : null;
        } else {
          const t = combatTarget || remembered;
          if (t) {
            const d = distTo(t);
            if (d < 14 * FP) goal = awayPoint(t.x, t.y, 6);
            else if (d > 55 * FP) goal = { x: t.x, y: t.y, field: null };
            else goal = null;
          } else goal = null;
        }
      } else if (u.kind === "missile") {
        // resupply first: an empty missile carrier is dead weight
        if ((u.ammo | 0) <= 2) {
          const dHome = Math.hypot(spawnPt[0] - u.x, spawnPt[1] - u.y);
          goal = dHome > 2.5 * FP ? { x: spawnPt[0], y: spawnPt[1], field: flowSpawn } : null;
        } else {
          const t = combatTarget || remembered;
          if (t) {
            const d = distTo(t);
            if (d < 8 * FP) goal = awayPoint(t.x, t.y, 6);
            else if (d > 38 * FP) goal = { x: t.x, y: t.y, field: null };
            else goal = null;
          } else goal = objectiveGoal(u, 0);
        }
      } else if (u.kind === "drone") {
        const obj = objectives[0];
        const px = obj ? obj.x : MAP.width * FP / 2;
        const py = obj ? obj.y : MAP.height * FP / 2;
        const waypoints = [
          [px, py],
          [px + 8 * FP, py - 6 * FP],
          [px - 8 * FP, py + 6 * FP],
        ];
        const wp = waypoints[patrolIdx % waypoints.length];
        if (Math.hypot(wp[0] - u.x, wp[1] - u.y) < 2 * FP) patrolIdx++;
        let near = null;
        for (const c of o.contacts) { const d = Math.hypot(c.x - u.x, c.y - u.y); if (d < 14 * FP) { near = c; break; } }
        goal = near ? awayPoint(near.x, near.y, 8) : { x: wp[0], y: wp[1], field: null };
      } else if (u.kind === "scout") {
        if (combatTarget) {
          const d = distTo(combatTarget);
          if (combatTarget.kind === "mbt" && d < 12 * FP) goal = awayPoint(combatTarget.x, combatTarget.y, 6);
          else if (d > spec.gun.maxRange * 0.8) goal = { x: combatTarget.x, y: combatTarget.y, field: null };
          else goal = null;
        } else goal = objectiveGoal(u, 1);
      } else if (u.kind === "apc") {
        goal = objectiveGoal(u, 0, true); // heaviest objective, park in it
        if (goal && Math.hypot(goal.x - u.x, goal.y - u.y) < 1.5 * FP) goal = null;
      } else {
        // mbt (and others): fight or take objectives
        // s3: MBT ammo is finite (18 rounds) — resupply at spawn when low
        const lowAmmo = u.kind === "mbt" && u.ammo !== undefined && u.ammo !== -1 && u.ammo <= 3;
        const atHome = Math.hypot(spawnPt[0] - u.x, spawnPt[1] - u.y) <= 3 * FP;
        if (lowAmmo && !atHome) {
          goal = { x: spawnPt[0], y: spawnPt[1], field: flowSpawn };
        } else if (lowAmmo && atHome && u.ammo < 12) {
          goal = null; // park and reload (1 round / 3 s, cold gun)
        } else if (combatTarget) {
          const d = distTo(combatTarget);
          if (d > spec.gun.maxRange * 0.85) goal = { x: combatTarget.x, y: combatTarget.y, field: null };
          else if (d < spec.gun.maxRange * 0.3) goal = awayPoint(combatTarget.x, combatTarget.y, 4);
          else goal = null; // in the pocket: hold and shoot
        } else goal = objectiveGoal(u, 0);
      }

      if (goal && o.canMove) {
        // separation: don't stack on friendlies
        let gx = goal.x, gy = goal.y;
        for (const f of myUnits) {
          if (f.id === u.id) continue;
          const d = Math.hypot(f.x - u.x, f.y - u.y);
          if (d < 1.6 * FP && d > 0) {
            const away = angTo(f.x, f.y, u.x, u.y);
            const rad = (away / FULL) * 2 * Math.PI;
            gx += Math.round(Math.cos(rad) * FP * 1.2);
            gy += Math.round(Math.sin(rad) * FP * 1.2);
          }
        }
        let wx, wy;
        if (goal.field && !fly) {
          const wp = flowStep(u.x, u.y, goal.field, false);
          wx = wp[0]; wy = wp[1];
          // if we stand on an unreachable tile, drive straight
          const [cx, cy] = tileAt(u.x, u.y);
          if (goal.field[idx(cx, cy)] < 0) { wx = gx; wy = gy; }
        } else if (fly) {
          wx = gx; wy = gy; // drones fly straight to the goal
        } else {
          wx = gx; wy = gy;
        }
        // fan out if the direct waypoint is blocked (ground units)
        let want = angTo(u.x, u.y, wx, wy);
        if (!fly) {
          const offsets = [0, 341, -341, 683, -683, 1024, -1024];
          for (const off of offsets) {
            const a = (want + off) & (FULL - 1);
            const rad = (a / FULL) * 2 * Math.PI;
            if (passableAhead(u.x, u.y, rad)) { want = a; break; }
          }
        }
        const d = angDiff(u.heading, want);
        order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
        order.throttle = Math.abs(d) > 512 ? Math.round(FP * 0.25) : FP;
        if (u.blocked) {
          const until = unstick.get(u.id) || 0;
          if (now < until) { order.throttle = -FP; order.steer = FP; }
          else unstick.set(u.id, now + 25);
        }
      }
      units.push(order);
    }
    return { units };
  },
};
