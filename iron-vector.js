// iron-vector — Autonomous Season 3 ("Combined Arms") Armor Controller for battle.training
// Original controller featuring:
//   - Precomputed terrain-aware flow fields (zero building/ruin collisions on nature/city/bridge)
//   - Tile-exact LOS, forest absorption, smoke occlusion, and friendly-fire lane checks
//   - Velocity-leading aim with halt-to-fire dispersion control
//   - Focus-fire target prioritization + anti-air separation (MBTs ignore airborne drones)
//   - Artillery incoming-shell evasion + ammo resupply routing
//   - Combined-arms role coordination (MBT / APC / Scout / Drone / Missile / Artillery / Engineer)

const FP = 65536;
const FULL = 4096;
const INV_FULL_2PI = (2 * Math.PI) / FULL;

let rules = null;
let map = null;
let side = 0;
let mapW = 0;
let mapH = 0;
let spawnTile = [0, 0];
let enemySpawnTile = [0, 0];
let spawnFP = [0, 0];
let centreFP = [0, 0];
let passableGrid = null;
let costGrid = null;
let objFields = [];
let spawnField = null;
let centreIdx = -1;
let unitMemory = {};

function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function dist2(ax, ay, bx, by) { const dx = bx - ax, dy = by - ay; return dx * dx + dy * dy; }
function angleTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1);
}
function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > FULL / 2 ? d - FULL : d;
}

function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= mapW || ty >= mapH) return false;
  return passableGrid[ty * mapW + tx] === 1;
}

function fpPassable(x, y) {
  return tilePassable(Math.floor(x / FP), Math.floor(y / FP));
}

function tileAt(x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= mapW || ty >= mapH) return -1;
  return map.terrain[ty * mapW + tx];
}

// Fast 4-connected BFS/multi-bucket Dijkstra flow field (target < 2ms per field in Node)
// Uses integer step costs: 2 (road), 3 (plain/bridge), 5 (ford), 6 (forest)
function buildFlowField(goalTx, goalTy) {
  const n = mapW * mapH;
  const distArr = new Int32Array(n);
  distArr.fill(0x3fffffff);
  const gx = clamp(goalTx, 0, mapW - 1);
  const gy = clamp(goalTy, 0, mapH - 1);

  // If goal tile is impassable, pick nearest passable tile
  let startIdx = gy * mapW + gx;
  if (!passableGrid[startIdx]) {
    let bestD = 1e9;
    for (let r = 1; r <= 6; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          const tx = gx + dx, ty = gy + dy;
          if (tilePassable(tx, ty)) {
            const d = dx * dx + dy * dy;
            if (d < bestD) { bestD = d; startIdx = ty * mapW + tx; }
          }
        }
      }
      if (bestD < 1e9) break;
    }
  }

  // Dial's bucket queue (max edge cost = 6)
  const MAXB = 8;
  const buckets = Array.from({ length: MAXB }, () => []);
  distArr[startIdx] = 0;
  buckets[0].push(startIdx);
  let cur = 0;
  let remaining = 1;

  while (remaining > 0) {
    let b = buckets[cur % MAXB];
    while (b.length === 0) {
      cur++;
      b = buckets[cur % MAXB];
    }
    const idx = b.pop();
    remaining--;
    const d0 = distArr[idx];
    if (d0 < cur) continue;

    const x = idx % mapW;
    const y = (idx - x) / mapW;

    if (x > 0) {
      const ni = idx - 1;
      if (passableGrid[ni]) {
        const nd = d0 + costGrid[ni];
        if (nd < distArr[ni]) { distArr[ni] = nd; buckets[nd % MAXB].push(ni); remaining++; }
      }
    }
    if (x < mapW - 1) {
      const ni = idx + 1;
      if (passableGrid[ni]) {
        const nd = d0 + costGrid[ni];
        if (nd < distArr[ni]) { distArr[ni] = nd; buckets[nd % MAXB].push(ni); remaining++; }
      }
    }
    if (y > 0) {
      const ni = idx - mapW;
      if (passableGrid[ni]) {
        const nd = d0 + costGrid[ni];
        if (nd < distArr[ni]) { distArr[ni] = nd; buckets[nd % MAXB].push(ni); remaining++; }
      }
    }
    if (y < mapH - 1) {
      const ni = idx + mapW;
      if (passableGrid[ni]) {
        const nd = d0 + costGrid[ni];
        if (nd < distArr[ni]) { distArr[ni] = nd; buckets[nd % MAXB].push(ni); remaining++; }
      }
    }
  }
  return distArr;
}

// Compute steering heading from a precomputed flow field with local smoothing
function flowHeading(field, ux, uy) {
  const tx = clamp(Math.floor(ux / FP), 0, mapW - 1);
  const ty = clamp(Math.floor(uy / FP), 0, mapH - 1);
  const idx = ty * mapW + tx;
  const curD = field[idx];
  if (curD === 0 || curD >= 0x3fffffff) return null;

  // Prefer the steepest descent among 4-connected neighbors (and diagonals only if both corners passable)
  let bestD = curD;
  let vx = 0, vy = 0;
  let bestNx = tx, bestNy = ty;

  const dirs4 = [[-1, 0], [1, 0], [0, -1], [0, 1]];
  for (let i = 0; i < 4; i++) {
    const nx = tx + dirs4[i][0], ny = ty + dirs4[i][1];
    if (!tilePassable(nx, ny)) continue;
    const nd = field[ny * mapW + nx];
    if (nd < bestD) { bestD = nd; bestNx = nx; bestNy = ny; }
  }

  // Smooth step 2 tiles ahead if straight line is passable
  let tx2 = bestNx, ty2 = bestNy;
  let d2 = bestD;
  for (let step = 0; step < 2; step++) {
    let nxtD = d2, nxtX = tx2, nxtY = ty2;
    for (let i = 0; i < 4; i++) {
      const nx = tx2 + dirs4[i][0], ny = ty2 + dirs4[i][1];
      if (!tilePassable(nx, ny)) continue;
      const nd = field[ny * mapW + nx];
      if (nd < nxtD) { nxtD = nd; nxtX = nx; nxtY = ny; }
    }
    if (nxtX === tx2 && nxtY === ty2) break;
    // Check midpoint passability to avoid cutting building corners
    if (!tilePassable(tx, nxtY) || !tilePassable(nxtX, ty)) break;
    tx2 = nxtX; ty2 = nxtY; d2 = nxtD;
  }

  vx = (tx2 + 0.5) * FP - ux;
  vy = (ty2 + 0.5) * FP - uy;
  if (vx === 0 && vy === 0) return null;
  return Math.round((Math.atan2(vy, vx) / (2 * Math.PI)) * FULL) & (FULL - 1);
}

// Check clear direct line of fire (blocks on ruin=6, building=8, >= forestStopsShellsAfter forest tiles, smoke)
function hasClearShot(ax, ay, bx, by, smokes, stopForest) {
  const d = dist(ax, ay, bx, by);
  const steps = Math.max(2, Math.ceil((d / FP) * 2));
  const inv = 1 / steps;
  let forestCount = 0;
  let lastTx = -1, lastTy = -1;
  for (let i = 1; i < steps; i++) {
    const t = i * inv;
    const px = ax + (bx - ax) * t;
    const py = ay + (by - ay) * t;
    const tx = Math.floor(px / FP), ty = Math.floor(py / FP);
    if (tx < 0 || ty < 0 || tx >= mapW || ty >= mapH) return false;
    if (tx !== lastTx || ty !== lastTy) {
      const cls = map.terrain[ty * mapW + tx];
      if (cls === 6 || cls === 8) return false;
      if (cls === 1) {
        forestCount++;
        if (forestCount >= stopForest) return false;
      }
      lastTx = tx; lastTy = ty;
    }
  }
  if (smokes && smokes.length) {
    const dx = bx - ax, dy = by - ay;
    const len2 = dx * dx + dy * dy;
    if (len2 > 0) {
      for (let s = 0; s < smokes.length; s++) {
        const sm = smokes[s];
        let proj = ((sm.x - ax) * dx + (sm.y - ay) * dy) / len2;
        if (proj < 0) proj = 0; else if (proj > 1) proj = 1;
        const cx = ax + proj * dx, cy = ay + proj * dy;
        const r = sm.radius + FP * 0.2;
        if (dist2(cx, cy, sm.x, sm.y) <= r * r) return false;
      }
    }
  }
  return true;
}

// Check if any alive friendly ground unit lies in the direct firing lane
function hasFriendlyFireRisk(shooter, tx, ty, allUnits) {
  const ax = shooter.x, ay = shooter.y;
  const dx = tx - ax, dy = ty - ay;
  const len2 = dx * dx + dy * dy;
  if (len2 < 1) return false;
  for (let i = 0; i < allUnits.length; i++) {
    const f = allUnits[i];
    if (!f.alive || f.id === shooter.id) continue;
    const fSpec = rules.units[f.kind];
    if (fSpec && fSpec.air) continue; // ground shells pass under drones
    const proj = ((f.x - ax) * dx + (f.y - ay) * dy) / len2;
    if (proj <= 0.02 || proj >= 0.98) continue;
    const cx = ax + proj * dx, cy = ay + proj * dy;
    const safeR = ((fSpec && fSpec.radius) ? fSpec.radius : FP * 0.6) + FP * 0.55;
    if (dist2(cx, cy, f.x, f.y) <= safeR * safeR) return true;
  }
  return false;
}

// Predict target position for direct projectile lead
function leadPosition(u, c, shellSpeed) {
  if (!shellSpeed || shellSpeed <= 0 || !c.speed) return [c.x, c.y];
  const d = dist(u.x, u.y, c.x, c.y);
  const t = clamp(d / shellSpeed, 0, 22);
  const rad = c.heading * INV_FULL_2PI;
  const lx = clamp(Math.round(c.x + Math.cos(rad) * c.speed * t), FP, (mapW - 1) * FP);
  const ly = clamp(Math.round(c.y + Math.sin(rad) * c.speed * t), FP, (mapH - 1) * FP);
  return [lx, ly];
}

// Safe steering helper that checks passability ahead before turning
function steerToward(order, u, spec, wantAngle, throttleFrac, avoidBackoff) {
  let chosen = wantAngle;
  const isAir = !!spec.air;
  if (!isAir) {
    const look = FP * 1.4;
    const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1536, -1536];
    for (let i = 0; i < offsets.length; i++) {
      const a = (wantAngle + offsets[i]) & (FULL - 1);
      const rad = a * INV_FULL_2PI;
      if (fpPassable(u.x + Math.cos(rad) * look, u.y + Math.sin(rad) * look)) {
        chosen = a;
        break;
      }
    }
  }
  const d = angDiff(u.heading, chosen);
  order.steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
  const absD = Math.abs(d);
  let thr = throttleFrac;
  if (absD > 900) thr = Math.round(thr * 0.12);
  else if (absD > 450) thr = Math.round(thr * 0.45);
  order.throttle = clamp(Math.round(FP * thr), -FP, FP);

  if (avoidBackoff && u.blocked && !isAir) {
    // Back up and rotate away from the block using deterministic per-unit sign
    const sign = (u.id & 1) === 0 ? 1 : -1;
    order.throttle = -Math.round(FP * 0.85);
    order.steer = sign * FP;
  }
}

// Choose best target for a unit
function pickBestTarget(u, spec, contacts, smokes, allUnits, focusCounts) {
  const gun = spec.gun;
  if (!gun || gun.mode === "none") return null;
  const isDirect = gun.mode === "direct" && !gun.lockTicks;
  const isAntiAir = !!gun.antiAir;
  const stopForest = rules.forestStopsShellsAfter ?? 4;
  const minR = gun.minRange || 0;
  const maxR = gun.maxRange || 0;

  let best = null;
  let bestScore = -1e9;
  for (let i = 0; i < contacts.length; i++) {
    const c = contacts[i];
    const cSpec = rules.units[c.kind] || {};
    if (isDirect && cSpec.air && !isAntiAir) continue; // MBT cannons pass under drones in S3
    const d = dist(u.x, u.y, c.x, c.y);
    if (d < minR * 0.9 || d > maxR * 1.15) continue;

    let clear = true;
    let ff = false;
    if (isDirect) {
      clear = hasClearShot(u.x, u.y, c.x, c.y, smokes, stopForest);
      ff = clear && rules.friendlyFire && hasFriendlyFireRisk(u, c.x, c.y, allUnits);
    }

    const inRange = d >= minR && d <= maxR;
    // Threat & value scoring
    let val = 50;
    if (c.kind === "artillery") val = 120;
    else if (c.kind === "missile") val = 115;
    else if (c.kind === "mbt") val = 100;
    else if (c.kind === "apc") val = 85;
    else if (c.kind === "scout") val = 70;
    else if (c.kind === "engineer") val = 65;
    else if (c.kind === "drone") val = isAntiAir ? 95 : -500;

    const hpFactor = 1.0 - (c.hpFrac / FP) * 0.65; // strongly prefer finishing low-HP enemies
    let score = val * (0.65 + hpFactor) - (d / FP) * 1.1;
    if (inRange) score += 80;
    if (clear) score += 60; else score -= 220;
    if (ff) score -= 260;
    if (focusCounts[c.id]) score += 28 * Math.min(2, focusCounts[c.id]); // coordinate focus fire

    if (score > bestScore) { bestScore = score; best = c; }
  }
  return best;
}

function chooseObjectiveIdx(u, objectives, tick, role) {
  const openAt = (rules.objectives && rules.objectives.centreOpensAt) || 0;
  let bestIdx = 0;
  let bestScore = -1e9;
  for (let i = 0; i < objectives.length; i++) {
    const o = objectives[i];
    const isCentre = (i === centreIdx);
    const closed = isCentre && tick < openAt;
    const dTiles = dist(u.x, u.y, o.x, o.y) / FP;
    let w = o.weight || 1;
    if (closed) {
      // Pre-position slightly before centre opens, don't waste early cap window
      const ticksLeft = openAt - tick;
      w = ticksLeft < 180 ? w * 0.9 : w * 0.15;
    }
    let mult = 1.0;
    if (o.owner === side && o.state === "held") mult = 0.25;
    else if (o.owner !== null && o.owner !== side) mult = 1.25;
    if (role === "scout" && !isCentre) mult *= 1.35;
    if (role === "apc" && isCentre && !closed) mult *= 1.45;
    const s = (w * mult) / (6 + dTiles * 0.35);
    if (s > bestScore) { bestScore = s; bestIdx = i; }
  }
  return bestIdx;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // Season 3 Combined Arms strong squad:
    // 2x MBT (heavy armor + 45 dmg) + 1x APC (2x capture weight + anti-air) -> 11/12 pts
    // On open nature maps, 2x MBT + drone + scout (12/12 pts) gives superior sensor/spotting edge.
    const fam = (h.map && h.map.family) || "nature";
    const candidates = fam === "city"
      ? [["mbt", "apc", "apc", "scout"], ["mbt", "mbt", "drone", "scout"], ["mbt", "mbt", "apc"]]
      : [["mbt", "mbt", "drone", "scout"], ["mbt", "apc", "apc", "scout"], ["mbt", "mbt", "scout", "scout"]];
    for (let i = 0; i < candidates.length; i++) {
      const pick = candidates[i];
      if (pick.length < d.min || pick.length > d.max) continue;
      const cost = pick.reduce((sum, k) => sum + (d.costs[k] ?? 99), 0);
      if (cost <= d.budget && pick.every(k => d.roster.includes(k))) return pick;
    }
    return undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    mapW = map.width;
    mapH = map.height;
    spawnTile = map.spawns[side];
    enemySpawnTile = map.spawns[1 - side];
    spawnFP = [(spawnTile[0] + 0.5) * FP, (spawnTile[1] + 0.5) * FP];
    centreFP = [Math.floor(mapW / 2) * FP + FP / 2, Math.floor(mapH / 2) * FP + FP / 2];
    unitMemory = {};

    const n = mapW * mapH;
    passableGrid = new Uint8Array(n);
    costGrid = new Uint8Array(n);
    const tSpeed = rules.terrainSpeed || {};
    for (let i = 0; i < n; i++) {
      const cls = map.terrain[i];
      const sp = tSpeed[cls] ?? 0;
      if (sp > 0) {
        passableGrid[i] = 1;
        if (cls === 5) costGrid[i] = 2;       // road: fast
        else if (cls === 1) costGrid[i] = 6;  // forest: slow
        else if (cls === 3) costGrid[i] = 5;  // ford: moderate-slow
        else costGrid[i] = 3;                 // plain / bridge
      } else {
        passableGrid[i] = 0;
        costGrid[i] = 255;
      }
    }

    // Identify centre objective (closest to map midpoint)
    const objs = h.objectives || [];
    let bestCD = 1e18;
    centreIdx = -1;
    objFields = [];
    for (let i = 0; i < objs.length; i++) {
      const o = objs[i];
      const cd = dist2(o.x, o.y, centreFP[0], centreFP[1]);
      if (cd < bestCD) { bestCD = cd; centreIdx = i; }
      objFields.push(buildFlowField(Math.floor(o.x / FP), Math.floor(o.y / FP)));
    }
    spawnField = buildFlowField(spawnTile[0], spawnTile[1]);
  },

  tick(o) {
    const orders = [];
    const alive = [];
    for (let i = 0; i < o.units.length; i++) {
      if (o.units[i].alive) alive.push(o.units[i]);
    }
    const objectives = o.objectives || [];
    const contacts = o.contacts || [];
    const smokes = o.smokes || [];
    const incoming = o.incoming || [];
    const stopForest = rules.forestStopsShellsAfter ?? 4;
    const focusCounts = {};

    // First pass: keep track of targets already assigned for coordinated focus fire
    for (let i = 0; i < alive.length; i++) {
      const u = alive[i];
      const spec = rules.units[u.kind];
      if (!spec) continue;
      const order = { id: u.id };
      const mem = unitMemory[u.id] || (unitMemory[u.id] = { stuckTicks: 0, escapeTicks: 0, escapeDir: 1, lastTarget: 0 });

      // Detect persistent stall
      if (u.blocked) {
        mem.stuckTicks++;
        if (mem.stuckTicks > 6 && mem.escapeTicks === 0) {
          mem.escapeTicks = 14;
          mem.escapeDir = -mem.escapeDir;
        }
      } else {
        mem.stuckTicks = 0;
      }

      // Check incoming artillery danger
      let evadeVec = null;
      for (let k = 0; k < incoming.length; k++) {
        const inc = incoming[k];
        if (dist(u.x, u.y, inc.x, inc.y) < FP * 4.5) {
          let ex = u.x - inc.x, ey = u.y - inc.y;
          if (ex === 0 && ey === 0) { ex = 1; ey = 0; }
          evadeVec = [u.x + ex * 3, u.y + ey * 3];
          break;
        }
      }

      // Determine ammo resupply need
      const needResupply = u.ammo === 0;

      // Pick target
      let target = null;
      if (u.kind === "missile") {
        // Missile prefers high-value visible target for persistent lock
        target = pickBestTarget(u, spec, contacts, smokes, alive, focusCounts);
      } else if (u.kind === "drone") {
        // Drones scout near nearest enemy, staying outside anti-air range
        let nearestEnemy = null, nd = 1e18;
        for (let k = 0; k < contacts.length; k++) {
          const d = dist(u.x, u.y, contacts[k].x, contacts[k].y);
          if (d < nd) { nd = d; nearestEnemy = contacts[k]; }
        }
        target = nearestEnemy;
      } else {
        target = pickBestTarget(u, spec, contacts, smokes, alive, focusCounts);
      }
      if (target) focusCounts[target.id] = (focusCounts[target.id] || 0) + 1;

      // ---- MOVEMENT ----
      if (o.canMove) {
        if (evadeVec) {
          const want = angleTo(u.x, u.y, evadeVec[0], evadeVec[1]);
          steerToward(order, u, spec, want, 1.0, false);
        } else if (mem.escapeTicks > 0 && !spec.air) {
          mem.escapeTicks--;
          order.throttle = -Math.round(FP * 0.8);
          order.steer = mem.escapeDir * FP;
        } else if (needResupply) {
          const ds = dist(u.x, u.y, spawnFP[0], spawnFP[1]);
          if (ds > ((rules.resupply && rules.resupply.radius) || FP * 3) * 0.7) {
            const want = flowHeading(spawnField, u.x, u.y) ?? angleTo(u.x, u.y, spawnFP[0], spawnFP[1]);
            steerToward(order, u, spec, want, 1.0, true);
          } else {
            order.throttle = 0;
            order.steer = 0;
          }
        } else if (u.kind === "drone") {
          // Drones fly aggressively to spot enemies while staying outside AA maxRange
          if (target) {
            const tSpec = rules.units[target.kind] || {};
            const hasAA = (tSpec.gun && tSpec.gun.antiAir) || (tSpec.secondary && tSpec.secondary.antiAir);
            const d = dist(u.x, u.y, target.x, target.y);
            const safeDist = hasAA ? (Math.max((tSpec.gun && tSpec.gun.maxRange) || 0, (tSpec.secondary && tSpec.secondary.maxRange) || 0) + FP * 4.5) : FP * 14;
            let want;
            if (d < safeDist) {
              want = angleTo(target.x, target.y, u.x, u.y); // kite away
            } else if (d > safeDist + FP * 7) {
              want = angleTo(u.x, u.y, target.x, target.y); // close in to spot
            } else {
              // orbit around enemy at safe spotting radius
              want = (angleTo(target.x, target.y, u.x, u.y) + 900) & (FULL - 1);
            }
            steerToward(order, u, spec, want, 1.0, false);
          } else {
            // Sweep toward enemy-side objective or centre
            const oi = chooseObjectiveIdx(u, objectives, o.tick, "drone");
            const goalObj = objectives[oi];
            const gx = goalObj ? goalObj.x : centreFP[0];
            const gy = goalObj ? goalObj.y : centreFP[1];
            const want = angleTo(u.x, u.y, gx, gy);
            steerToward(order, u, spec, want, 1.0, false);
          }
        } else if (u.kind === "artillery") {
          if (target) {
            const d = dist(u.x, u.y, target.x, target.y);
            if (d < spec.gun.minRange * 1.4) {
              const want = angleTo(target.x, target.y, u.x, u.y);
              steerToward(order, u, spec, want, 0.9, true);
            } else if (d > spec.gun.maxRange * 0.92) {
              const want = angleTo(u.x, u.y, target.x, target.y);
              steerToward(order, u, spec, want, 0.8, true);
            } else {
              order.throttle = 0; order.steer = 0;
            }
          } else {
            order.throttle = 0; order.steer = 0;
          }
        } else {
          // Ground combat units: MBT, APC, Scout, Missile, Engineer
          const oi = chooseObjectiveIdx(u, objectives, o.tick, u.kind);
          const goalObj = objectives[oi];
          const dGoal = goalObj ? dist(u.x, u.y, goalObj.x, goalObj.y) : 1e9;
          const inCap = goalObj && dGoal < (goalObj.radius * 0.72);
          const gun = spec.gun;
          const hasDirect = gun && gun.mode === "direct" && !gun.lockTicks;
          const tDist = target ? dist(u.x, u.y, target.x, target.y) : 1e18;
          const tClear = target && hasDirect && hasClearShot(u.x, u.y, target.x, target.y, smokes, stopForest);
          const tFF = target && hasDirect && rules.friendlyFire && hasFriendlyFireRisk(u, target.x, target.y, alive);

          // Halt-to-fire discipline for MBT/APC to eliminate moveDispersion!
          const almostReady = hasDirect && u.reload <= (u.kind === "mbt" ? 12 : 6);
          const inSweetSpot = target && tClear && !tFF && tDist <= gun.maxRange * 0.94 && (u.kind !== "scout" || u.hp < 35);

          if (inSweetSpot && almostReady) {
            // Stop and align front armor toward target
            order.throttle = 0;
            const aim = angleTo(u.x, u.y, target.x, target.y);
            const hd = angDiff(u.heading, aim);
            if (Math.abs(hd) > 300) {
              order.steer = clamp(Math.round((hd / Math.max(1, spec.turnRate)) * FP), -FP, FP);
            } else {
              order.steer = 0;
            }
          } else if (u.kind === "missile" && target && tDist < FP * 14) {
            // Keep missile carrier out of brawl range
            const want = angleTo(target.x, target.y, u.x, u.y);
            steerToward(order, u, spec, want, 0.9, true);
          } else if (target && tDist < FP * 12 && u.kind === "mbt" && u.reload > 18) {
            // Subtle reverse/angle while MBT reloads up close
            const aim = angleTo(u.x, u.y, target.x, target.y);
            const hd = angDiff(u.heading, aim);
            order.steer = clamp(Math.round((hd / Math.max(1, spec.turnRate)) * FP), -FP, FP);
            order.throttle = u.hp < 90 ? -Math.round(FP * 0.5) : 0;
          } else if (inCap && (!target || tDist > (hasDirect ? gun.maxRange * 0.85 : FP * 20))) {
            // Hold objective and point hull toward enemy spawn or target
            order.throttle = 0;
            const watchPt = target ? [target.x, target.y] : [(enemySpawnTile[0] + 0.5) * FP, (enemySpawnTile[1] + 0.5) * FP];
            const hd = angDiff(u.heading, angleTo(u.x, u.y, watchPt[0], watchPt[1]));
            order.steer = Math.abs(hd) > 80 ? clamp(Math.round((hd / Math.max(1, spec.turnRate)) * FP), -FP, FP) : 0;
          } else if (goalObj && objFields[oi]) {
            const want = flowHeading(objFields[oi], u.x, u.y) ?? angleTo(u.x, u.y, goalObj.x, goalObj.y);
            steerToward(order, u, spec, want, 1.0, true);
          } else if (target && hasDirect && tDist > gun.maxRange * 0.88) {
            const want = angleTo(u.x, u.y, target.x, target.y);
            steerToward(order, u, spec, want, 1.0, true);
          }
        }
      }

      // ---- WEAPONS ----
      if (target) {
        const gun = spec.gun;
        if (gun.lockTicks) {
          // Missile carrier: send target every tick to build/maintain lock
          order.target = target.id;
          const d = dist(u.x, u.y, target.x, target.y);
          if (u.lockTarget === target.id && u.lockTicks >= gun.lockTicks && u.reload === 0 && u.ammo !== 0 && d >= gun.minRange && d <= gun.maxRange) {
            order.fire = true;
          }
        } else if (gun.mode === "direct") {
          const aimPt = leadPosition(u, target, gun.shellSpeed);
          order.aimAt = aimPt;
          const d = dist(u.x, u.y, aimPt[0], aimPt[1]);
          const aimAng = angleTo(u.x, u.y, aimPt[0], aimPt[1]);
          const aimed = Math.abs(angDiff(u.turret, aimAng)) <= Math.max(8, gun.aimTolerance);
          const clear = hasClearShot(u.x, u.y, aimPt[0], aimPt[1], smokes, stopForest);
          const ff = rules.friendlyFire && hasFriendlyFireRisk(u, aimPt[0], aimPt[1], alive);
          if (u.reload === 0 && aimed && d <= gun.maxRange && u.ammo !== 0 && clear && !ff) {
            order.fire = true;
          }
        } else if (gun.mode === "indirect") {
          const d = dist(u.x, u.y, target.x, target.y);
          if (u.reload === 0 && u.ammo !== 0 && d >= gun.minRange && d <= gun.maxRange) {
            order.fire = [target.x, target.y];
          } else if (spec.secondary && u.reload2 === 0 && d <= spec.secondary.maxRange) {
            order.fire = true;
          }
        } else if (spec.secondary && u.reload2 === 0) {
          const d = dist(u.x, u.y, target.x, target.y);
          if (d <= spec.secondary.maxRange) order.fire = true;
        }
      }

      // Engineer abilities
      if (u.kind === "engineer" && u.charges) {
        if (u.charges.mine > 0 && (o.tick % 90 === 20)) {
          const nearObj = objectives.some(ob => dist(u.x, u.y, ob.x, ob.y) < ob.radius + FP * 2);
          if (nearObj && fpPassable(u.x, u.y)) order.ability = "mine";
        } else if (u.charges.smoke > 0 && u.hp < 50 && target) {
          order.ability = "smoke";
        }
      }

      orders.push(order);
    }

    return { units: orders };
  },
};
