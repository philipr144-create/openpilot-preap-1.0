/* NAP 3D Scene Shadow-Mode Evaluator (Read-Only · Zero Vehicle Control)
 *
 * Tests map matching accuracy, Tesla MCU2 vs comma GPS agreement, vision lane
 * detection consistency, and exit-corridor widening detection directly inside
 * the 3D scene's existing map coordination loop.
 *
 * Compares:
 *   1. Legacy single-frame nearest-segment snap (baseline)
 *   2. Topology-aware HMM (Viterbi) road matcher with ambiguity margin
 *   3. Vision lane/road-edge geometry vs matched OSM road metadata
 *   4. MCU2 CAN GPS (display_gps) vs comma GPS (gps) separation
 *
 * Strictly visualization & logging only. Never transmits control commands.
 */
(function (root) {
  'use strict';

  const finite = Number.isFinite;
  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  const RAD = Math.PI / 180;
  const DEG = 180 / Math.PI;
  const EARTH = 6371000;
  const RAMP_CLASSES = new Set(['motorway_link', 'trunk_link', 'primary_link', 'secondary_link']);

  function angleDiffDeg(a, b) {
    return Math.abs(((a - b + 540) % 360) - 180);
  }

  function enuFromOrigin(gps, origin) {
    if (!gps || !origin || !finite(gps.lat) || !finite(gps.lon) || !finite(origin.lat) || !finite(origin.lon)) {
      return null;
    }
    return [
      (gps.lon - origin.lon) * RAD * EARTH * Math.cos(origin.lat * RAD),
      (gps.lat - origin.lat) * RAD * EARTH,
    ];
  }

  function quantile(sorted, q) {
    if (!sorted.length) return null;
    const idx = clamp(Math.floor(q * (sorted.length - 1)), 0, sorted.length - 1);
    return sorted[idx];
  }

  /* ----------------------------------------------------------------------
   * 1. Directed Topology Graph Builder (from /api/world/map roads[])
   * ---------------------------------------------------------------------- */
  function clusterEndpoints(points, tolM) {
    const nodes = [];
    const grid = new Map();
    const cell = Math.max(1.0, tolM);
    function key(ix, iy) { return ix + ':' + iy; }
    return {
      idFor(x, y) {
        const ix = Math.floor(x / cell);
        const iy = Math.floor(y / cell);
        for (let dx = -1; dx <= 1; dx++) {
          for (let dy = -1; dy <= 1; dy++) {
            const list = grid.get(key(ix + dx, iy + dy));
            if (!list) continue;
            for (const nid of list) {
              const n = nodes[nid];
              if (Math.hypot(n[0] - x, n[1] - y) <= tolM) return nid;
            }
          }
        }
        const nid = nodes.length;
        nodes.push([x, y]);
        const k = key(ix, iy);
        if (!grid.has(k)) grid.set(k, []);
        grid.get(k).push(nid);
        return nid;
      },
    };
  }

  function buildRoadGraph(roads, nodeTolM = 2.5) {
    const segments = [];
    const outgoing = new Map();
    const cluster = clusterEndpoints(null, nodeTolM);

    function addSeg(seg) {
      if (seg.length <= 0.25) return;
      segments.push(seg);
      if (!outgoing.has(seg.fromNode)) outgoing.set(seg.fromNode, []);
      outgoing.get(seg.fromNode).push(segments.length - 1);
    }

    for (const r of (Array.isArray(roads) ? roads : [])) {
      if (!r || !Array.isArray(r.points) || r.points.length < 2) continue;
      if (r.is_parking) continue;
      const wayId = String(r.way_id != null ? r.way_id : r.id != null ? r.id : '');
      const highway = String(r.highway || 'unknown');
      const oneway = !!r.oneway || highway === 'motorway' || highway === 'motorway_link';
      const layer = Number.isInteger(r.layer) ? r.layer : 0;
      const widthM = finite(r.width_m) ? clamp(r.width_m, 2.5, 34.0) : null;
      const lanesMapped = finite(r.lanes_mapped) ? r.lanes_mapped : (finite(r.lanes) ? r.lanes : null);
      const lanesForward = finite(r.lanes_forward) ? r.lanes_forward : null;
      const lanesBackward = finite(r.lanes_backward) ? r.lanes_backward : null;
      const name = String(r.name || highway || 'Road');
      const isRamp = RAMP_CLASSES.has(highway);
      const reverseOnly = !!r.oneway_reverse;

      const nodeIds = r.points.map(p => (
        Array.isArray(p) && p.length >= 2 && finite(p[0]) && finite(p[1])
          ? cluster.idFor(p[0], p[1])
          : -1
      ));

      for (let i = 0; i < r.points.length - 1; i++) {
        const a = r.points[i], b = r.points[i + 1];
        const na = nodeIds[i], nb = nodeIds[i + 1];
        if (na < 0 || nb < 0 || na === nb) continue;
        const dx = b[0] - a[0], dy = b[1] - a[1];
        const length = Math.hypot(dx, dy);
        if (length <= 0.25) continue;
        const fwdBearing = (Math.atan2(dx, dy) * DEG + 360) % 360;
        const revBearing = (fwdBearing + 180) % 360;
        const base = {
          wayId, name, highway, oneway, layer, widthM,
          lanesMapped, lanesForward, lanesBackward, isRamp, length,
        };
        if (reverseOnly) {
          addSeg({
            ...base, segId: wayId + ':' + i + ':r', fromNode: nb, toNode: na,
            ax: b[0], ay: b[1], bx: a[0], by: a[1], bearing: revBearing,
          });
        } else {
          addSeg({
            ...base, segId: wayId + ':' + i + ':f', fromNode: na, toNode: nb,
            ax: a[0], ay: a[1], bx: b[0], by: b[1], bearing: fwdBearing,
          });
          if (!oneway) {
            addSeg({
              ...base, segId: wayId + ':' + i + ':r', fromNode: nb, toNode: na,
              ax: b[0], ay: b[1], bx: a[0], by: a[1], bearing: revBearing,
            });
          }
        }
      }
    }
    return { segments, outgoing };
  }

  function projectToSegment(seg, px, py) {
    const dx = seg.bx - seg.ax, dy = seg.by - seg.ay;
    const len2 = dx * dx + dy * dy;
    if (len2 <= 1e-8) return { t: 0, x: seg.ax, y: seg.ay, dist: Math.hypot(px - seg.ax, py - seg.ay) };
    const t = clamp(((px - seg.ax) * dx + (py - seg.ay) * dy) / len2, 0, 1);
    const x = seg.ax + t * dx, y = seg.ay + t * dy;
    return { t, x, y, dist: Math.hypot(px - x, py - y) };
  }

  /* ----------------------------------------------------------------------
   * 2. Legacy Single-Frame Nearest-Segment Matcher (Baseline Comparison)
   * ---------------------------------------------------------------------- */
  class LegacyRoadMatcher {
    constructor() {
      this.lastWayId = null;
    }
    match(graph, px, py, headingDeg) {
      if (!graph || !graph.segments.length) return null;
      let best = null;
      for (const seg of graph.segments) {
        const pr = projectToSegment(seg, px, py);
        if (pr.dist > 35.0) continue;
        const hErr = finite(headingDeg) ? angleDiffDeg(seg.bearing, headingDeg) : 0;
        const score = pr.dist + (seg.wayId === this.lastWayId ? -6.0 : 0.0) + hErr * 0.08;
        if (!best || score < best.score) {
          best = {
            score, segId: seg.segId, wayId: seg.wayId, name: seg.name,
            highway: seg.highway, isRamp: seg.isRamp, dist: pr.dist,
            headingErrDeg: finite(headingDeg) ? hErr : null,
            sx: pr.x, sy: pr.y, bearing: seg.bearing, layer: seg.layer,
          };
        }
      }
      if (best) this.lastWayId = best.wayId;
      return best;
    }
    reset() { this.lastWayId = null; }
  }

  /* ----------------------------------------------------------------------
   * 3. Topology-Aware HMM (Viterbi) Road Matcher
   * ---------------------------------------------------------------------- */
  class HMMRoadMatcher {
    constructor() {
      this.graph = null;
      this.geometryId = null;
      this.stateLogp = new Map(); // segIndex -> normalized log probability
      this.lastSample = null;
      this.lastResult = null;
      this.MAX_DIST_M = 35.0;
      this.HEADING_MIN_SPEED = 2.0;
      this.SIGMA_HEADING_DEG = 22.0;
      this.MIN_MARGIN = 1.6;
      this.DISCONNECTED_PENALTY = 14.0;
      this.BACKWARD_PENALTY = 9.0;
    }

    setGraph(geometryId, graph) {
      if (this.geometryId === geometryId && this.graph) return;
      this.geometryId = geometryId;
      this.graph = graph;
      this.stateLogp.clear();
      this.lastSample = null;
      this.lastResult = null;
    }

    reset() {
      this.stateLogp.clear();
      this.lastSample = null;
      this.lastResult = null;
    }

    _transitionCost(prevIdx, nextIdx, travelM, headingDeg) {
      if (prevIdx === nextIdx) return 0.0;
      const segs = this.graph.segments;
      const prev = segs[prevIdx];
      const next = segs[nextIdx];
      if (prev.toNode === next.fromNode) {
        const turnAngle = angleDiffDeg(prev.bearing, next.bearing);
        let cost = 0.2 + 0.015 * Math.max(0, turnAngle - 25);
        if (finite(headingDeg) && turnAngle > 25) {
          const hErr = angleDiffDeg(next.bearing, headingDeg);
          if (hErr > 20) cost += 4.5;
        }
        return cost;
      }
      const midList = this.graph.outgoing.get(prev.toNode);
      if (midList) {
        const maxBridge = Math.max(25, travelM + 15);
        for (const midIdx of midList) {
          const mid = segs[midIdx];
          if (mid && mid.toNode === next.fromNode && mid.length <= maxBridge) {
            return 1.0;
          }
        }
      }
      if (prev.fromNode === next.toNode) return this.BACKWARD_PENALTY;
      return this.DISCONNECTED_PENALTY;
    }

    update({ timeS, x, y, speedMps = 0, headingDeg = null, errorBudgetM = 6.0, source = 'unknown' }) {
      if (!this.graph || !this.graph.segments.length) {
        return { valid: false, reason: 'empty_graph', ambiguous: true, source };
      }
      if (![timeS, x, y, speedMps, errorBudgetM].every(finite)) {
        return { valid: false, reason: 'invalid_input', ambiguous: true, source };
      }

      let travelM = 0;
      if (this.lastSample) {
        const dt = timeS - this.lastSample.timeS;
        if (dt < 0) {
          this.reset();
          return { valid: false, reason: 'clock_reset', ambiguous: true, source };
        }
        if (dt > 3.5) {
          this.stateLogp.clear();
        } else {
          const moveM = Math.hypot(x - this.lastSample.x, y - this.lastSample.y);
          travelM = 0.5 * (this.lastSample.speedMps + speedMps) * dt;
          if (dt <= 2.0 && moveM > Math.max(22.0, travelM + 2.5 * errorBudgetM + 12.0)) {
            return { valid: false, reason: 'gps_jump_rejected', ambiguous: true, source };
          }
          if (speedMps < 0.5 && this.lastSample.speedMps < 0.5 && this.lastResult && this.lastResult.valid) {
            this.lastSample = { timeS, x, y, speedMps };
            return this.lastResult;
          }
        }
      }

      const segs = this.graph.segments;
      const sigmaPos = clamp(errorBudgetM, 3.5, 20.0);
      const useHeading = speedMps >= this.HEADING_MIN_SPEED && finite(headingDeg);
      const candidates = new Map();

      for (let i = 0; i < segs.length; i++) {
        const seg = segs[i];
        const pr = projectToSegment(seg, x, y);
        if (pr.dist > this.MAX_DIST_M) continue;
        let cost = 0.5 * (pr.dist / sigmaPos) ** 2;
        let hErr = null;
        if (useHeading) {
          hErr = angleDiffDeg(seg.bearing, headingDeg);
          cost += 0.5 * (hErr / this.SIGMA_HEADING_DEG) ** 2;
          if (hErr > 95) cost += 12.0;
        }
        candidates.set(i, { logp: -cost, pr, hErr });
      }

      if (!candidates.size) {
        this.stateLogp.clear();
        this.lastSample = { timeS, x, y, speedMps };
        this.lastResult = { valid: false, reason: 'off_road', ambiguous: true, source };
        return this.lastResult;
      }

      const nextLogp = new Map();
      if (!this.stateLogp.size) {
        for (const [idx, c] of candidates) nextLogp.set(idx, c.logp);
      } else {
        for (const [nextIdx, c] of candidates) {
          let bestPrev = -Infinity;
          for (const [prevIdx, prevLp] of this.stateLogp) {
            const score = prevLp - this._transitionCost(prevIdx, nextIdx, travelM, useHeading ? headingDeg : null);
            if (score > bestPrev) bestPrev = score;
          }
          nextLogp.set(nextIdx, bestPrev + c.logp);
        }
      }

      let maxLp = -Infinity;
      for (const lp of nextLogp.values()) if (lp > maxLp) maxLp = lp;
      this.stateLogp.clear();
      const ranked = [];
      for (const [idx, lp] of nextLogp) {
        const norm = lp - maxLp;
        if (norm >= -20.0) {
          this.stateLogp.set(idx, norm);
          ranked.push([idx, norm]);
        }
      }
      ranked.sort((a, b) => b[1] - a[1]);

      const [bestIdx, bestLp] = ranked[0];
      const bestSeg = segs[bestIdx];
      const bestCand = candidates.get(bestIdx);
      let runnerUpLp = -20.0;
      for (let k = 1; k < ranked.length; k++) {
        if (segs[ranked[k][0]].wayId !== bestSeg.wayId) {
          runnerUpLp = ranked[k][1];
          break;
        }
      }
      const margin = bestLp - runnerUpLp;
      const ambiguous = margin < this.MIN_MARGIN;

      this.lastSample = { timeS, x, y, speedMps };
      this.lastResult = {
        valid: true,
        reason: ambiguous ? 'matched_ambiguous' : 'matched',
        segId: bestSeg.segId,
        wayId: bestSeg.wayId,
        name: bestSeg.name,
        highway: bestSeg.highway,
        isRamp: bestSeg.isRamp,
        layer: bestSeg.layer,
        widthM: bestSeg.widthM,
        lanesMapped: bestSeg.lanesMapped,
        lanesForward: bestSeg.lanesForward,
        lanesBackward: bestSeg.lanesBackward,
        dist: bestCand.pr.dist,
        headingErrDeg: bestCand.hErr,
        margin,
        ambiguous,
        sx: bestCand.pr.x,
        sy: bestCand.pr.y,
        bearing: bestSeg.bearing,
        source,
      };
      return this.lastResult;
    }
  }

  /* ----------------------------------------------------------------------
   * 4. Vision Lane Detection & Exit-Corridor Widening Evaluator
   *    (Matches ExitCorridorGate._check_opening in noo_candidate)
   * ---------------------------------------------------------------------- */
  function sampleLateralMean(pts, xLo, xHi) {
    if (!Array.isArray(pts)) return null;
    let sum = 0, count = 0;
    for (const p of pts) {
      if (Array.isArray(p) && p.length >= 2 && finite(p[0]) && finite(p[1]) && p[0] >= xLo && p[0] <= xHi) {
        sum += p[1];
        count++;
      }
    }
    return count ? sum / count : null;
  }

  function checkExitOpening(side, lines, edges, laneLineMinProb = 0.35) {
    // openpilot coordinates: x = forward (m), y = RIGHT positive / LEFT negative (m).
    const isLeft = side === 'left';
    const sign = isLeft ? -1 : 1;
    const edge = Array.isArray(edges) ? edges[isLeft ? 0 : 1] : null;
    const egoLine = Array.isArray(lines) ? lines.find(l => l.idx === (isLeft ? 1 : 2)) : null;

    if (!edge || !Array.isArray(edge.pts) || edge.pts.length < 4) {
      return { open: false, reason: 'edge_missing', nearM: null, farM: null, wideningM: null };
    }
    if (!egoLine || !Array.isArray(egoLine.pts) || !finite(egoLine.confidence) || egoLine.confidence < laneLineMinProb) {
      return { open: false, reason: 'ego_lane_low_conf', nearM: null, farM: null, wideningM: null };
    }
    // Curve-invariant opening check: subtract egoLine y(x) at BOTH near & far horizons.
    const nearEdge = sampleLateralMean(edge.pts, 0, 12);
    const farEdge = sampleLateralMean(edge.pts, 25, 65);
    const nearLine = sampleLateralMean(egoLine.pts, 0, 12);
    const farLine = sampleLateralMean(egoLine.pts, 25, 65);
    if (nearEdge === null || farEdge === null || nearLine === null || farLine === null) {
      return { open: false, reason: 'insufficient_horizon', nearM: null, farM: null, wideningM: null };
    }
    const sNear = sign * (nearEdge - nearLine);
    const sFar = sign * (farEdge - farLine);
    const widening = sFar - sNear;
    if (sFar < 1.8) {
      return { open: false, reason: 'no_opening_edge_closed', nearM: sNear, farM: sFar, wideningM: widening };
    }
    if (widening < 2.0) {
      return { open: false, reason: 'flat_guardrail_or_shoulder', nearM: sNear, farM: sFar, wideningM: widening };
    }
    return { open: true, reason: 'exit_opening_verified', nearM: sNear, farM: sFar, wideningM: widening };
  }

  function evaluateVisionLanes(visionData, hmmMatch) {
    const lines = Array.isArray(visionData?.lines) ? visionData.lines : [];
    const edges = Array.isArray(visionData?.edges) ? visionData.edges : [];
    const lt = visionData?.laneTelemetry || {};

    const has = (idx, minConf = 0.30) => lines.some(l => l.idx === idx && finite(l.confidence) && l.confidence >= minConf);
    const hasLeftAdj = has(0);
    const hasEgoL = has(1);
    const hasEgoR = has(2);
    const hasRightAdj = has(3);

    const visibleLaneCount = (hasEgoL || hasEgoR ? 1 : 0) + (hasLeftAdj ? 1 : 0) + (hasRightAdj ? 1 : 0);
    let egoLaneLabel = 'Unresolved';
    if (hasEgoL && hasEgoR) {
      if (!hasLeftAdj && !hasRightAdj) egoLaneLabel = 'Single / Only';
      else if (hasLeftAdj && !hasRightAdj) egoLaneLabel = 'Rightmost';
      else if (!hasLeftAdj && hasRightAdj) egoLaneLabel = 'Leftmost';
      else egoLaneLabel = 'Center';
    } else if (hasEgoL || hasEgoR) {
      egoLaneLabel = '1-line est.';
    }

    let measuredRoadWidthM = null;
    if (edges.length >= 2) {
      const eL = sampleLateralMean(edges[0]?.pts, 0, 15);
      const eR = sampleLateralMean(edges[1]?.pts, 0, 15);
      if (eL !== null && eR !== null && eR > eL && eR - eL <= 30) {
        measuredRoadWidthM = eR - eL;
      }
    }
    const osmWidthM = hmmMatch && finite(hmmMatch.widthM) ? hmmMatch.widthM : null;
    const widthErrorM = measuredRoadWidthM !== null && osmWidthM !== null ? measuredRoadWidthM - osmWidthM : null;

    const leftOpening = checkExitOpening('left', lines, edges);
    const rightOpening = checkExitOpening('right', lines, edges);

    // Shadow exit verdict: what ExitCorridorGate would say right now (ZERO control)
    const speedMps = finite(visionData?.speed) ? visionData.speed : 0;
    const sideOpen = rightOpening.open ? 'right' : leftOpening.open ? 'left' : null;
    let shadowExitStatus = 'HOLD_NO_OPENING';
    let shadowExitReason = rightOpening.reason;
    if (!hmmMatch || !hmmMatch.valid) {
      shadowExitStatus = 'BLOCKED';
      shadowExitReason = 'hmm_unavailable';
    } else if (hmmMatch.ambiguous) {
      shadowExitStatus = 'BLOCKED_ANNOUNCE_ONLY';
      shadowExitReason = 'hmm_match_ambiguous';
    } else if (hmmMatch.dist > 15.0) {
      shadowExitStatus = 'BLOCKED';
      shadowExitReason = 'cross_track_over_15m';
    } else if (speedMps < 8.0) {
      shadowExitStatus = 'CITY_SPEED_ONLY';
      shadowExitReason = 'below_highway_exit_band';
    } else if (sideOpen) {
      shadowExitStatus = 'CORRIDOR_OPEN_' + sideOpen.toUpperCase();
      shadowExitReason = 'exit_opening_verified';
    }

    return {
      laneAvailable: !!lt.laneAvailable,
      inLaneOffsetM: finite(lt.inLaneOffsetM) ? lt.inLaneOffsetM : null,
      visibleLaneCount,
      egoLaneLabel,
      measuredRoadWidthM,
      osmWidthM,
      widthErrorM,
      leftOpening,
      rightOpening,
      shadowExitStatus,
      shadowExitReason,
    };
  }

  /* ----------------------------------------------------------------------
   * 5. Bounded Shadow Telemetry Recorder + Summary Statistics
   * ---------------------------------------------------------------------- */
  class ShadowEvaluator {
    constructor(maxSamples = 1800) {
      this.maxSamples = maxSamples;
      this.hmm = new HMMRoadMatcher();
      this.legacy = new LegacyRoadMatcher();
      this.graph = null;
      this.geometryId = null;
      this.lastVision = null;
      this.resetStats();
    }

    resetStats() {
      this.samples = [];
      this.lastHmmWay = null;
      this.lastLegacyWay = null;
      this.hmmSwitches = 0;
      this.legacySwitches = 0;
      this.divergedCount = 0;
      this.hmmAmbiguousCount = 0;
      this.laneLockCount = 0;
      this.leftOpenCount = 0;
      this.rightOpenCount = 0;
      this.exitQualifiedCount = 0;
      this.exitBlockedCount = 0;
      this.lastReport = null;
    }

    setGeometry(geometry) {
      if (!geometry || !Array.isArray(geometry.roads) || !geometry.geometry_id) return;
      if (this.geometryId === geometry.geometry_id && this.graph) return;
      this.geometryId = geometry.geometry_id;
      this.graph = buildRoadGraph(geometry.roads, 2.5);
      this.hmm.setGraph(geometry.geometry_id, this.graph);
      this.legacy.reset();
    }

    setVisionSnapshot(visionData) {
      this.lastVision = visionData || null;
    }

    evaluate({ nowS, origin, mcuGps, commaGps, primaryFix, speedMps = 0, headingDeg = null, errorBudgetM = 6.0, source = 'unknown' }) {
      const mcuEnu = enuFromOrigin(mcuGps, origin);
      const commaEnu = enuFromOrigin(commaGps, origin);
      const mcuVsCommaM = (mcuEnu && commaEnu)
        ? Math.hypot(mcuEnu[0] - commaEnu[0], mcuEnu[1] - commaEnu[1])
        : null;

      const xy = enuFromOrigin(primaryFix, origin);
      if (!xy || !this.graph) {
        this.lastReport = {
          valid: false,
          source,
          mcuVsCommaM,
          hmm: { valid: false, reason: !this.graph ? 'no_map_graph' : 'no_gps', ambiguous: true },
          legacy: null,
          lane: evaluateVisionLanes(this.lastVision, null),
          diverged: false,
          summary: this.summary(),
        };
        return this.lastReport;
      }

      const hmm = this.hmm.update({
        timeS: nowS,
        x: xy[0],
        y: xy[1],
        speedMps,
        headingDeg,
        errorBudgetM,
        source,
      });
      const legacy = this.legacy.match(this.graph, xy[0], xy[1], headingDeg);
      const lane = evaluateVisionLanes(this.lastVision, hmm);
      const diverged = !!(hmm.valid && legacy && hmm.wayId !== legacy.wayId);

      // Update counters
      if (hmm.valid) {
        if (this.lastHmmWay !== null && hmm.wayId !== this.lastHmmWay) this.hmmSwitches++;
        this.lastHmmWay = hmm.wayId;
        if (hmm.ambiguous) this.hmmAmbiguousCount++;
      }
      if (legacy) {
        if (this.lastLegacyWay !== null && legacy.wayId !== this.lastLegacyWay) this.legacySwitches++;
        this.lastLegacyWay = legacy.wayId;
      }
      if (diverged) this.divergedCount++;
      if (lane.laneAvailable) this.laneLockCount++;
      if (lane.leftOpening.open) this.leftOpenCount++;
      if (lane.rightOpening.open) this.rightOpenCount++;
      if (lane.shadowExitStatus.startsWith('CORRIDOR_OPEN_')) this.exitQualifiedCount++;
      else if (lane.shadowExitStatus.startsWith('BLOCKED')) this.exitBlockedCount++;

      const entry = {
        t: Number(nowS.toFixed(3)),
        src: source,
        sep: mcuVsCommaM !== null ? Number(mcuVsCommaM.toFixed(2)) : null,
        hmmWay: hmm.valid ? hmm.wayId : null,
        hmmName: hmm.valid ? hmm.name : null,
        hmmDist: hmm.valid ? Number(hmm.dist.toFixed(2)) : null,
        hmmHerr: hmm.valid && finite(hmm.headingErrDeg) ? Number(hmm.headingErrDeg.toFixed(1)) : null,
        hmmMargin: hmm.valid ? Number(hmm.margin.toFixed(2)) : null,
        hmmAmb: !!hmm.ambiguous,
        hmmRamp: !!(hmm.valid && hmm.isRamp),
        legWay: legacy ? legacy.wayId : null,
        legDist: legacy ? Number(legacy.dist.toFixed(2)) : null,
        div: diverged,
        laneOk: lane.laneAvailable,
        laneIdx: lane.egoLaneLabel,
        wErr: lane.widthErrorM !== null ? Number(lane.widthErrorM.toFixed(2)) : null,
        exitStatus: lane.shadowExitStatus,
        lOpen: lane.leftOpening.open,
        rOpen: lane.rightOpening.open,
      };
      this.samples.push(entry);
      if (this.samples.length > this.maxSamples) this.samples.shift();

      this.lastReport = {
        valid: true,
        source,
        mcuVsCommaM,
        hmm,
        legacy,
        lane,
        diverged,
        summary: this.summary(),
      };
      return this.lastReport;
    }

    summary() {
      const n = this.samples.length;
      const seps = this.samples.map(s => s.sep).filter(finite).sort((a, b) => a - b);
      const dists = this.samples.map(s => s.hmmDist).filter(finite).sort((a, b) => a - b);
      const herrs = this.samples.map(s => s.hmmHerr).filter(finite);
      const wErrs = this.samples.map(s => s.wErr).filter(finite).map(Math.abs);
      const mean = arr => arr.length ? arr.reduce((a, b) => a + b, 0) / arr.length : null;
      return {
        samples: n,
        mcuVsCommaMedianM: seps.length ? Number(quantile(seps, 0.5).toFixed(2)) : null,
        mcuVsCommaMaxM: seps.length ? Number(seps[seps.length - 1].toFixed(2)) : null,
        hmmCrossTrackMeanM: dists.length ? Number(mean(dists).toFixed(2)) : null,
        hmmCrossTrackP95M: dists.length ? Number(quantile(dists, 0.95).toFixed(2)) : null,
        hmmHeadingErrMeanDeg: herrs.length ? Number(mean(herrs).toFixed(1)) : null,
        hmmAmbiguousPct: n ? Number(((this.hmmAmbiguousCount / n) * 100).toFixed(1)) : 0,
        hmmSwitches: this.hmmSwitches,
        legacySwitches: this.legacySwitches,
        divergedCount: this.divergedCount,
        laneLockPct: n ? Number(((this.laneLockCount / n) * 100).toFixed(1)) : 0,
        widthErrorMeanM: wErrs.length ? Number(mean(wErrs).toFixed(2)) : null,
        leftOpenCount: this.leftOpenCount,
        rightOpenCount: this.rightOpenCount,
        exitQualifiedCount: this.exitQualifiedCount,
        exitBlockedCount: this.exitBlockedCount,
      };
    }

    exportJSON() {
      return JSON.stringify({
        schema: 'nap_3d_shadow_test_v1',
        control_enabled: false,
        exported_at: new Date().toISOString(),
        geometry_id: this.geometryId,
        summary: this.summary(),
        samples: this.samples,
      }, null, 2);
    }
  }

  const api = {
    buildRoadGraph,
    LegacyRoadMatcher,
    HMMRoadMatcher,
    checkExitOpening,
    evaluateVisionLanes,
    ShadowEvaluator,
    enuFromOrigin,
    angleDiffDeg,
  };
  root.ShadowEvaluator = api;
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
})(typeof globalThis !== 'undefined' ? globalThis : this);

(function(root) {
  "use strict";
  const finite = Number.isFinite;
  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  const EARTH = 6371e3, RAD = Math.PI / 180, DEG = 180 / Math.PI;
  function point(p) {
    return Array.isArray(p) && p.length >= 2 && finite(p[0]) && finite(p[1]) && Math.abs(p[0]) <= 250 && Math.abs(p[1]) <= 100 && (p.length === 2 || finite(p[2]) && Math.abs(p[2]) <= 30);
  }
  function renderPoint(p) {
    return [-p[1], -(finite(p[2]) ? p[2] : 0), p[0]];
  }
  function category(label = "unknown") {
    const l = String(label).toLowerCase();
    if (/person|pedestrian/.test(l)) return "person";
    if (/motorcycle/.test(l)) return "motorcycle";
    if (/bicycle|cyclist/.test(l)) return "bicycle";
    if (/bus/.test(l)) return "bus";
    if (/truck|suv|pickup|van/.test(l)) return "truck";
    if (/traffic.light/.test(l)) return "traffic_light";
    if (/stop.sign/.test(l)) return "stop_sign";
    return /car|vehicle/.test(l) ? "car" : "unknown";
  }
  function elevation(path, z) {
    if (!Array.isArray(path)) return 0;
    const pts = path.filter(point);
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      const az = finite(a[2]) ? a[2] : 0, bz = finite(b[2]) ? b[2] : 0;
      if (b[0] > a[0] && z >= a[0] && z <= b[0]) return -(az + (bz - az) * (z - a[0]) / (b[0] - a[0]));
    }
    return 0;
  }
// Match the actual corridor surface, including its native camera-height datum.
function groundHeight(data,x=0,z=0){
 const edges=data.edges||[];
 function sample(points){
  const pts=(points||[]).filter(point);if(!pts.length)return null;
  let a=pts[0],b=a;
  for(let i=1;i<pts.length;i++){b=pts[i];if(z<=b[0])break;a=b;}
  const t=b[0]>a[0]?clamp((z-a[0])/(b[0]-a[0]),0,1):0;
  return [a[1]+(b[1]-a[1])*t,-((a[2]||0)+((b[2]||0)-(a[2]||0))*t)];
 }
 if(edges.length>=2&&edges[0].pts&&edges[0].pts.length>=4&&edges[1].pts&&edges[1].pts.length>=4){
  const a=sample(edges[0].pts),b=sample(edges[1].pts);
  if(a&&b)return a[1]+(b[1]-a[1])*(Math.abs(b[0]-a[0])>.001?clamp((x-a[0])/(b[0]-a[0]),0,1):.5)+.008;
 }
 const near=sample(data.path);return near?near[1]+(data.path&&data.path.length>=4 ? .008:0):0;
}
// Offline map roads are planar. Their display overlays share that plane;
// terrain elevation remains available unchanged in Scene mode and telemetry.
function displayGroundHeight(data,x=0,z=0,mode='scene'){
 return mode==='map'?groundHeight(data,0,0):groundHeight(data,x,z);
}
function roadDisplayData(data,mode='scene'){
 if(mode!=='map')return data;
 const y=groundHeight(data,0,0)-.018,flatten=pts=>(pts||[]).map(p=>[p[0],p[1],-y]);
 return {...data,path:flatten(data.path),lines:(data.lines||[]).map(l=>({...l,pts:flatten(l.pts)})),edges:(data.edges||[]).map(e=>({...e,pts:flatten(e.pts)}))};
}
// Static observations arrive in partial datagrams. Their identity and actual
// observation expiry survive an omitted row; a new source/pose epoch resets them.
const primitiveCache=new Map();let primitiveScope='',primitiveSequence=-1,primitivePose=null;
function clientPrimitives(perception,fresh,elapsed,now){
 const ext=perception.client_scene,valid=ext&&ext.v===1&&Number.isSafeInteger(ext.e);
 const scope=valid?perception.session_id+':'+ext.e:null;
 if(scope!==null&&scope!==primitiveScope){primitiveCache.clear();primitiveScope=scope;primitiveSequence=-1;primitivePose=null;}
 const compactFresh=!perception.stale&&finite(perception.receive_age_ms)&&perception.receive_age_ms+elapsed<750;
 if(compactFresh&&valid&&finite(ext.age)&&ext.age>=0&&ext.age<1000&&Array.isArray(ext.g)&&perception.sequence!==primitiveSequence){
  primitiveSequence=perception.sequence;
  const transport=(perception.receive_age_ms||0)+elapsed, m=ext.m;
  const poseValid=Array.isArray(m)&&m.length===5&&m.every(finite)&&Number.isSafeInteger(m[0])&&Math.abs(m[1])<1e7&&Math.abs(m[2])<1e7&&m[4]>=0&&m[4]+ext.age+transport<1000;
  if(poseValid){
   if(primitivePose&&primitivePose.epoch!==m[0])primitiveCache.clear();
   primitivePose={epoch:m[0],x:m[1],z:m[2],yaw:m[3],at:now-ext.age-transport-m[4]};
  }
  for(const r of ext.g.slice(0,8)){
   if(!Array.isArray(r)||r.length!==11||typeof r[0]!=='string'||r[0].length>24||!['tree','shrub','building','barrier'].includes(r[1])||!r.slice(2).every(finite))continue;
   if(Math.abs(r[2])>100||Math.abs(r[3])>20||r[4]<-20||r[4]>150||r.slice(5,8).some(v=>v<.1||v>50)||Math.abs(r[8])>Math.PI+.01||r[9]<.35||r[9]>1||r[10]<0)continue;
   const age=ext.age+r[10]+transport,ttl=poseValid?5000:1500;if(age>=ttl)continue;
   let world=null;
   if(poseValid){const c=Math.cos(m[3]),sn=Math.sin(m[3]);world={x:m[1]-c*r[2]+sn*r[4],z:m[2]+sn*r[2]+c*r[4],yaw:m[3]-r[8],epoch:m[0]};}
   primitiveCache.set(r[0],{id:r[0],kind:r[1],x:r[2],z:r[4],size:r.slice(5,8),yaw:r[8],confidence:r[9],at:now,until:now+ttl-age,world});
  }
  while(primitiveCache.size>32)primitiveCache.delete(primitiveCache.keys().next().value);
 }
 const rows=[];
 for(const[id,p]of primitiveCache){
  if(now>=p.until){primitiveCache.delete(id);continue;}
  let x=p.x,z=p.z,yaw=p.yaw,remaining=p.until-now;
  if(p.world){
   if(!primitivePose||p.world.epoch!==primitivePose.epoch)continue;
   remaining=Math.min(remaining,1500-(now-primitivePose.at));if(remaining<=0)continue;
   const c=Math.cos(primitivePose.yaw),sn=Math.sin(primitivePose.yaw),dx=p.world.x-primitivePose.x,dz=p.world.z-primitivePose.z;
   x=-(c*dx-sn*dz);z=sn*dx+c*dz;yaw=primitivePose.yaw-p.world.yaw;
  }
  rows.push({...p,x,z,yaw,elapsed_s:0,worldAnchored:!!p.world,opacity:Math.min(1,remaining/500)});
 }
 return rows;
}

  function roadTangentDegAt(path, z) {
    if (!Array.isArray(path) || path.length < 2) return 0;
    const pts = path.filter(point);
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      if (b[0] > a[0] && (z <= b[0] || i === pts.length - 1)) {
        return Math.atan2(b[1] - a[1], b[0] - a[0]) * DEG;
      }
    }
    return 0;
  }
  function computeLaneTelemetry(plan) {
    var _a, _b, _c, _d;
    const lanes = Array.isArray(plan == null ? void 0 : plan.lanes) ? plan.lanes : [];
    const edges = Array.isArray(plan == null ? void 0 : plan.edges) ? plan.edges : [];
    let leftEgo = null, rightEgo = null, outerLeft = null, outerRight = null;
    for (const l of lanes) {
      if (!finite(l.prob) || l.prob < 0.55 || !Array.isArray(l.pts) || l.pts.length < 2 || !l.pts.every(point)) continue;
      if (l.idx === 1) leftEgo = l;
      else if (l.idx === 2) rightEgo = l;
      else if (l.idx === 0) outerLeft = l;
      else if (l.idx === 3) outerRight = l;
    }
    let inLaneOffsetM = 0;
    let laneYawDeg = 0;
    let laneAvailable = false, lanePairReliable = false, laneWidthM = null;
    if (leftEgo && rightEgo && rightEgo.pts[0][1] - leftEgo.pts[0][1] >= 2.4 && rightEgo.pts[0][1] - leftEgo.pts[0][1] <= 5.5) {
      const yL = leftEgo.pts[0][1], yR = rightEgo.pts[0][1];
      inLaneOffsetM = -(yL + yR) * 0.5;
      const p0L = leftEgo.pts[0], p2L = leftEgo.pts[Math.min(3, leftEgo.pts.length - 1)];
      const p0R = rightEgo.pts[0], p2R = rightEgo.pts[Math.min(3, rightEgo.pts.length - 1)];
      const slopeL = (p2L[1] - p0L[1]) / Math.max(1, p2L[0] - p0L[0]);
      const slopeR = (p2R[1] - p0R[1]) / Math.max(1, p2R[0] - p0R[0]);
      laneYawDeg = -Math.atan((slopeL + slopeR) * 0.5) * DEG;
      laneAvailable = true;
      laneWidthM = yR - yL;
      lanePairReliable = leftEgo.prob >= .75 && rightEgo.prob >= .75 && laneWidthM >= 2.6 && laneWidthM <= 4.8 && Math.abs(Math.atan(slopeL)-Math.atan(slopeR))*DEG < 5;
    } else if (((leftEgo == null ? void 0 : leftEgo.prob) || 0) >= 0.65 || ((rightEgo == null ? void 0 : rightEgo.prob) || 0) >= 0.65) {
      const ref = leftEgo || rightEgo;
      const expectedHalf = leftEgo ? -1.85 : 1.85;
      inLaneOffsetM = -(ref.pts[0][1] - expectedHalf);
      const p0 = ref.pts[0], p2 = ref.pts[Math.min(3, ref.pts.length - 1)];
      laneYawDeg = -Math.atan((p2[1] - p0[1]) / Math.max(1, p2[0] - p0[0])) * DEG;
      laneAvailable = true;
    }
    let roadCenterOffsetM = inLaneOffsetM;
    let roadCenterReliable = false;
    if (edges.length >= 2 && ((_b = (_a = edges[0]) == null ? void 0 : _a.pts) == null ? void 0 : _b.length) && ((_d = (_c = edges[1]) == null ? void 0 : _c.pts) == null ? void 0 : _d.length) && point(edges[0].pts[0]) && point(edges[1].pts[0])) {
      const eL = edges[0].pts[0][1], eR = edges[1].pts[0][1];
      const stdL = finite(edges[0].std) ? edges[0].std : 2;
      const stdR = finite(edges[1].std) ? edges[1].std : 2;
      if (stdL < 2.2 && stdR < 2.2 && eR > eL && eR - eL >= 4.2 && eR - eL <= 24) {
        roadCenterOffsetM = -(eL + eR) * 0.5;
        roadCenterReliable = true;
      } else if (laneAvailable) {
        const hasLeftAdj = outerLeft && outerLeft.prob > 0.3;
        const hasRightAdj = outerRight && outerRight.prob > 0.3;
        if (!hasLeftAdj && !hasRightAdj) {
          roadCenterOffsetM = 1.7 + inLaneOffsetM;
        } else if (hasLeftAdj && !hasRightAdj) {
          roadCenterOffsetM = 1.85 + inLaneOffsetM;
        } else if (!hasLeftAdj && hasRightAdj) {
          roadCenterOffsetM = -1.85 + inLaneOffsetM;
        }
      }
    } else if (laneAvailable) {
      roadCenterOffsetM = 1.7 + inLaneOffsetM;
    }
    return {
      laneAvailable, lanePairReliable, laneWidthM,
      roadCenterReliable,
      leftAdjacent: !!(outerLeft && outerLeft.prob >= 0.65),
      rightAdjacent: !!(outerRight && outerRight.prob >= 0.65),
      inLaneOffsetM: clamp(inLaneOffsetM, -2.2, 2.2),
      roadCenterOffsetM: clamp(roadCenterOffsetM, -8, 8),
      laneYawDeg: clamp(laneYawDeg, -20, 20)
    };
  }
  function normalize(state, elapsedMs = 0, nowMs=typeof performance!=='undefined'?performance.now():Date.now()) {
    var _a, _b, _c, _d;
    const staleState = finite(state.state_age_ms) && state.state_age_ms + elapsedMs > 1200;
    const candidate = state.plan || {};
    const staleModel = candidate.source_valid === false || finite(candidate.source_age_ms) && candidate.source_age_ms + elapsedMs > 1500;
    const plan = staleState || staleModel ? {} : candidate;
    const perception = state.perception || {};
    const car = state.car || {};
    const egoPath = (Array.isArray(plan.path || plan.ego) ? plan.path || plan.ego : []).filter(point).slice(0, 64);
    const leads = Array.isArray(plan.leads) ? plan.leads : [];
    const used = /* @__PURE__ */ new Set(), objects = [];
    let unlocatedPixel = 0;
    const version = perception.track_lifecycle_version || 0;
    const pipelineAge = version >= 3 ? perception.inference_age_ms : (_a = perception.observation_age_ms) != null ? _a : 0;
    const pipelineBudget = version >= 3 ? Math.min(2e3, Math.max(1e3, 2.5 * (perception.inference_ms || 0) + 250)) : 650;
    const fresh = !perception.pipeline_stale && finite(pipelineAge) && pipelineAge + elapsedMs < pipelineBudget && !perception.stale && finite(perception.receive_age_ms) && perception.receive_age_ms + elapsedMs < 750;
    if (fresh && Array.isArray(perception.objects)) {
      for (const o of perception.objects.slice(0, 96)) {
        const modern = perception.track_lifecycle_version >= 2;
        if (modern && (!["confirmed", "coasting"].includes(o.track_state) || !finite(version >= 3 ? o.last_seen_age_ms : o.observation_age_ms) || (version >= 3 ? o.last_seen_age_ms : o.observation_age_ms) + elapsedMs > 1100)) continue;
        const raw = o.pos3d || {}, cat = category(o.label || o.category);
        const registration = perception.ego_registration;
        let p = { x: raw.x, y: raw.y, z: raw.z };
        let cameraRotation = null;
        let registered = perception.coordinate_frame === "ego_right_up_forward_m";
        if (!registered && perception.coordinate_frame === "right_up_forward_m" && (registration == null ? void 0 : registration.valid) === true) {
          const matrix = registration.camera_to_ego;
          if (Array.isArray(matrix) && matrix.length === 16 && matrix.every(finite)) {
            const m = matrix, rows = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]];
            const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
            const det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
            const rigid = rows.every((row) => Math.abs(dot(row, row) - 1) < 0.03) && Math.abs(dot(rows[0], rows[1])) < 0.03 && Math.abs(dot(rows[0], rows[2])) < 0.03 && Math.abs(dot(rows[1], rows[2])) < 0.03 && Math.abs(det - 1) < 0.03 && Math.max(Math.abs(m[3]), Math.abs(m[7]), Math.abs(m[11])) < 5 && Math.abs(m[12]) + Math.abs(m[13]) + Math.abs(m[14]) + Math.abs(m[15] - 1) < 1e-3;
            if (rigid && [raw.x, raw.y, raw.z].every(finite)) {
              p = { x: m[0] * raw.x + m[1] * raw.y + m[2] * raw.z + m[3], y: m[4] * raw.x + m[5] * raw.y + m[6] * raw.z + m[7], z: m[8] * raw.x + m[9] * raw.y + m[10] * raw.z + m[11] };
              registered = true;
              cameraRotation = m;
            }
          }
        }
        if (![p.x, p.y, p.z].every(finite) || p.z <= 0 || p.z > 200 || Math.abs(p.x) > 100) continue;
        const clientEstimate=perception.client_scene&&perception.client_scene.v===1&&perception.client_scene.estimated===true&&perception.coordinate_frame==='ego_right_up_forward_m';
        const located = registered && (clientEstimate || o.calibration_valid === true && finite(o.distance_confidence) && o.distance_confidence >= 0.6 && (!finite(o.position_uncertainty) || o.position_uncertainty <= 5));
        if (!located) {
          unlocatedPixel++;
          continue;
        }
        // Object direction is independent evidence; a range association must
        // not overwrite it or attach an oncoming car to an ego-lane lead.
        const headingMeasured=finite(o.heading_deg)&&finite(o.heading_confidence)&&o.heading_confidence>=0.5&&["motion","pose","keypoints","orientation_model"].includes(o.heading_source);
        let measuredHeading=headingMeasured?o.heading_deg:null;
        if(headingMeasured&&cameraRotation){const a=o.heading_deg*RAD;measuredHeading=Math.atan2(cameraRotation[0]*Math.sin(a)+cameraRotation[2]*Math.cos(a),cameraRotation[8]*Math.sin(a)+cameraRotation[10]*Math.cos(a))*DEG;}
        const compatibleDirection=measuredHeading===null||Math.abs(angleDeltaDeg(roadTangentDegAt(egoPath,p.z),measuredHeading))<=65;
        let best = -1, cost = Infinity;
        if (compatibleDirection && ["car", "truck", "bus"].includes(cat)) {
          leads.forEach((l2, i) => {
            if (used.has(i) || ![l2.x, l2.y].every(finite) || !finite(l2.prob) || l2.prob < 0.35) return;
            const dx = Math.abs(l2.x - p.z), dy = Math.abs(l2.y - p.x), c = dx + dy * 2.5;
            if (dx < Math.min(6, Math.max(2.5, p.z * 0.12)) && dy < 0.75 && c < cost) {
              best = i;
              cost = c;
            }
          });
        }
        const l = leads[best];
        if (l) used.add(best);
        const objZ = l ? l.x : p.z;
        // Associate range only. Keep the observed image bearing rather
        // than moving a car sideways to the lead selector's point.
        const objX = l ? p.x * objZ / p.z : p.x;
        const roadTan = roadTangentDegAt(egoPath, objZ);
        const aRel = finite(o.a_rel_mps2) ? o.a_rel_mps2 : 0;
        const rawVRel = finite(o.v_rel_mps) ? o.v_rel_mps : 0, rawVLat = finite(o.v_lat_mps) ? o.v_lat_mps : 0;
        const vRel = clamp(l && finite(l.v) && finite(car.vEgo) ? l.v - car.vEgo : cameraRotation ? cameraRotation[8] * rawVLat + cameraRotation[10] * rawVRel : rawVRel, -40, 40);
        const vLat = clamp(cameraRotation ? cameraRotation[0] * rawVLat + cameraRotation[2] * rawVRel : rawVLat, -15, 15);
        const isBraking = !!o.is_braking || aRel < -1.1 || objZ < 22 && vRel < -2.5;
        const movingInward = objX > 1.2 && vLat < -0.28 || objX < -1.2 && vLat > 0.28;
        const ttlc = movingInward ? (Math.abs(objX) - 1.5) / Math.max(0.1, Math.abs(vLat)) : 99;
        const isCutIn = !!o.is_cut_in || movingInward && ttlc < 2.4 && objZ < 45;
        const supportedHeading = measuredHeading!==null;
        const heading = supportedHeading?measuredHeading:roadTan;
        objects.push({
          id: "p" + (perception.session_id || "legacy") + ":" + o.id,
          cat,
          leadId: l ? (l.id ? "c:" + l.id : "r" + best) : null,
          x: objX,
          z: objZ,
          up: elevation(egoPath, objZ),
          confidence: clamp(finite(o.confidence) ? o.confidence : 0.8, 0, 1),
          uncertainty: Math.max(0.3, finite(o.position_uncertainty) ? o.position_uncertainty : 2.5),
          inferred: !o.calibration_valid || !finite(o.distance_confidence) || o.distance_confidence < 0.6,
          source: l ? "fused" : "vision",
          distanceSource: l ? (l.radar ? "radar" : "openpilot_model") : "camera_estimate",
          lateralSource: "registered_camera",
          cutIn: isCutIn,
          braking: isBraking,
          ttc: finite(o.ttc_s) ? o.ttc_s : vRel < -0.5 ? objZ / Math.abs(vRel) : 99,
          vz: vRel,
          vx: vLat,
          speedMph: Math.max(0, ((car.vEgo || 0) + vRel) * 2.236936),
          trackState: o.track_state || "confirmed",
          observedAge: Math.max(o.last_seen_age_ms||0,o.observation_age_ms||0),
          headingSource: supportedHeading ? o.heading_source : "road_prior",
          headingConfidence: supportedHeading ? clamp(o.heading_confidence, 0, 1) : 0.35,
          heading
        });
      }
    }
    leads.slice(0, 16).forEach((l, i) => {
      if (!used.has(i) && [l.x, l.y, l.prob].every(finite) && l.x > 0 && l.x < 200 && l.prob > 0.2) {
        const vRel = finite(l.v) && finite(car.vEgo) ? l.v - car.vEgo : 0;
        objects.push({
          id: l.id ? "c:" + l.id : "r" + i,
          cat: category(l.label || l.category || "unknown"),
          x: l.y,
          z: l.x,
          up: elevation(egoPath, l.x),
          confidence: l.prob,
          uncertainty: 2,
          inferred: false,
          source: l.radar ? "radar" : "model",
          cutIn: false,
          braking: vRel < -2.2 && l.x < 35,
          ttc: vRel < -0.5 ? l.x / Math.abs(vRel) : 99,
          vz: vRel,
          vx: 0,
          speedMph: Math.max(0, (finite(l.v) ? l.v : car.vEgo || 0) * 2.236936),
          heading: roadTangentDegAt(egoPath, l.x)
        });
      }
    });
    const groundSamples = [];
    for (const item of [...plan.lanes || [], ...plan.edges || []]) {
      if (finite(item.prob) && item.prob < 0.5 || finite(item.std) && item.std > 1.5) continue;
      const p = (_b = item.pts) == null ? void 0 : _b.find((p2) => point(p2) && Math.abs(p2[0]) <= 2 && finite(p2[2]) && Math.abs(p2[2]) < 3);
      if (p) groundSamples.push(p[2]);
    }
    groundSamples.sort((a, b) => a - b);
    const groundZ = groundSamples.length ? groundSamples[Math.floor(groundSamples.length / 2)] : 0;
    const roadPoints = (pts) => pts.filter(point).slice(0, 128).map((p) => [p[0], p[1], (p[2] || 0) - groundZ]);
    const lines = [];
    for (const lane of (Array.isArray(plan.lanes) ? plan.lanes : []).slice(0, 8)) {
      const prob = lane.prob;
      if (!finite(prob) || prob < 0.18 || !Array.isArray(lane.pts)) continue;
      const pts = roadPoints(lane.pts);
      if (pts.length > 1) {
        lines.push({
          pts,
          confidence: clamp(prob, 0, 1),
          idx: lane.idx,
          isEgo: lane.idx === 1 || lane.idx === 2
        });
      }
    }
    const edges = [];
    for (const edge of (Array.isArray(plan.edges) ? plan.edges : []).slice(0, 4)) {
      const std = finite(edge.std) ? edge.std : 2;
      const conf = clamp(1 / (1 + std * 0.45), 0.15, 0.95);
      if (!Array.isArray(edge.pts)) continue;
      const pts = roadPoints(edge.pts);
      if (pts.length > 1) edges.push({ pts, confidence: conf, std });
    }
    const structures = [];
    for (const g of (Array.isArray(plan.scene_geometry) ? plan.scene_geometry : []).slice(0, 32)) {
      if (!["vision", "map"].includes(g.source) || !finite(g.confidence) || g.confidence < 0.25 || !finite(g.age_ms) || g.age_ms + elapsedMs > 1e3) continue;
      const pts = Array.isArray(g.pts) ? g.pts.filter(point).slice(0, 128) : [];
      if (pts.length > 1) structures.push({ ...g, pts });
    }
    const laneTelemetry = computeLaneTelemetry(plan);
    const at = (line, z) => {
      var _a2;
      const pts = ((_a2 = line == null ? void 0 : line.pts) == null ? void 0 : _a2.filter(point)) || [];
      for (let i = 1; i < pts.length; i++) if (z >= pts[i - 1][0] && z <= pts[i][0] && pts[i][0] > pts[i - 1][0]) return pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * (z - pts[i - 1][0]) / (pts[i][0] - pts[i - 1][0]);
      return null;
    };
    for (const obj of objects) {
      obj.laneContext = "unresolved";
      const boundaries = (plan.lanes || []).filter((l) => finite(l.prob) && l.prob >= 0.55);
      for (const [l, r, label] of [[1, 2, "ego lane"], [0, 1, "left adjacent"], [2, 3, "right adjacent"]]) {
        const a = at(boundaries.find((x) => x.idx === l), obj.z), b = at(boundaries.find((x) => x.idx === r), obj.z);
        if (a !== null && b !== null && a < b && obj.x >= a && obj.x <= b) {
          obj.laneContext = label;
          break;
        }
      }
    }
    return {
      objects,
      lines,
      edges,
      structures,
      path: roadPoints(egoPath),
      clientPrimitives:clientPrimitives(perception,fresh,elapsedMs,nowMs),clientScene:!!(perception.client_scene&&perception.client_scene.v===1),
      fresh,
      unlocatedPixel,
      groundReferenceM: groundZ,
      pixelReceived: !perception.stale && finite(perception.receive_age_ms) && perception.receive_age_ms + elapsedMs < 750,
      detectorCount: (_c = perception.detector_objects_count) != null ? _c : null,
      tentativeCount: (_d = perception.tentative_tracks_count) != null ? _d : null,
      laneTelemetry,
      car: {
        vEgo: !staleState && finite(car.vEgo) ? car.vEgo : 0,
        aEgo: finite(car.aEgo) ? car.aEgo : 0,
        steer: finite(car.steer) ? car.steer : 0,
        brakePressed: !!car.brakePressed,
        leftBlinker: !!car.leftBlinker,
        rightBlinker: !!car.rightBlinker
      },
      driveActive: !!(state.drive && state.drive.active),
      speed: !staleState && finite(car.vEgo) ? car.vEgo : 0
    };
  }
  function laneTraffic(data, road = null) {
    const boundaries = [0, 1, 2, 3].map(idx => data.lines.find(line => line.idx === idx && line.confidence >= .55));
    const at = (line, z) => {
      if (!line) return null;
      for (let i = 1; i < line.pts.length; i++) {
        const [a, b] = [line.pts[i - 1], line.pts[i]];
        if (a[0] <= z && z <= b[0] && b[0] > a[0]) {
          const slope = (b[1]-a[1])/(b[0]-a[0]);
          return {x:a[1]+slope*(z-a[0]),slope};
        }
      }
      return null;
    };
    const objects = [];
    for (const o of data.objects) {
      const lead = o.source === 'radar' || o.source === 'model';
      if (!lead && !['car', 'truck', 'bus', 'motorcycle', 'unknown'].includes(o.cat)) {
        objects.push(o);
        continue;
      }
      const lines = boundaries.map(line => at(line, o.z));
      const pair = index => {
        const [left,right]=[lines[index],lines[index+1]];
        return left && right && right.x-left.x>=2.4 && right.x-left.x<=5.2 ? [left,right] : null;
      };
      const ego = pair(1);
      const laneIndex = [1,0,2].find(i=> {
        const lane=pair(i);
        return ego && lane && o.x>=lane[0].x && o.x<=lane[1].x;
      });
      const measuredHeading = ['motion','pose','keypoints','orientation_model','tracked_motion'].includes(o.headingSource)
        && o.headingConfidence>=.6 && finite(o.heading);
      if (laneIndex===undefined) {
        if (!ego && lead) objects.push({...o,laneContext:'lead · lanes unavailable'});
        continue;
      }
      const [left,right]=pair(laneIndex);
      const tangent=Math.atan((left.slope+right.slope)/2)*DEG;
      const error=measuredHeading?Math.abs(angleDeltaDeg(tangent,o.heading)):null;
      let direction=laneIndex===1?1:0;
      if(laneIndex!==1 && road?.oneway) direction=1;
      else if(laneIndex!==1 && road?.twoWayTwoLane){
        if(laneIndex!==0)continue;
        direction=-1;
      }else if(laneIndex!==1 && error!==null){
        if(error<=45)direction=1;
        else if(error>=135)direction=-1;
      }
      if (!direction || (error!==null && (direction===1?error>65:error<115))) continue;
      // Lead estimates have an ego-lane selection prior. Require a camera
      // track before assigning any of them to an adjacent lane.
      if (lead && laneIndex!==1) continue;
      if (lead && data.objects.some(other => other.leadId === o.id && other.source === 'fused')) continue;
      if (lead && objects.some(other => ['radar', 'model', 'fused'].includes(other.source)
          && Math.abs(other.x - o.x) < .85 && Math.abs(other.z - o.z) < 1.5)) continue;
      const heading=measuredHeading?o.heading:tangent+(direction===-1?180:0);
      objects.push({...o, heading, directionKnown:true,
        laneContext:laneIndex===1?'ego lane':direction===-1?'oncoming lane':'adjacent travel lane'});
    }
    return objects;
  }

  function angleDelta(a, b) {
    return Math.atan2(Math.sin(b - a), Math.cos(b - a));
  }
  function angleDeltaDeg(a, b) {
    return (b - a + 540) % 360 - 180;
  }
  function validGeo(g) {
    return g && finite(g.lat) && finite(g.lon) && Math.abs(g.lat) <= 90 && Math.abs(g.lon) <= 180;
  }
  function enu(g, origin) {
    return [(g.lon - origin.lon) * RAD * EARTH * Math.cos(origin.lat * RAD), (g.lat - origin.lat) * RAD * EARTH];
  }
  function enuToRender(point2, ego, bearing) {
    const a = bearing * RAD, e = point2[0] - ego[0], n = point2[1] - ego[1];
    return [-e * Math.cos(a) + n * Math.sin(a), e * Math.sin(a) + n * Math.cos(a)];
  }
  function roadHeading(geometry, position, way, direction) {
    const xy = enu(position, geometry.origin);
    let best = null;
    for (const r of geometry.roads) {
      if (String(r.way_id) !== String(way)) continue;
      for (let i = 1; i < r.points.length; i++) {
        const a = r.points[i - 1], b = r.points[i], dx = b[0] - a[0], dy = b[1] - a[1], d = dx * dx + dy * dy;
        if (d < 0.01) continue;
        const t = Math.max(0, Math.min(1, ((xy[0] - a[0]) * dx + (xy[1] - a[1]) * dy) / d)), distance = Math.hypot(xy[0] - a[0] - t * dx, xy[1] - a[1] - t * dy);
        if (!best || distance < best.distance) best = { distance, bearing: (Math.atan2(dx, dy) / RAD + (direction === -1 ? 180 : 0) + 360) % 360 };
      }
    }
    return best;
  }
  class MapAnchor {
    constructor() {
      this.geometry = null;
      this.pose = null;
      this.lastMono = {};
      this.heading = null;
      this.reason = "waiting for GPS / map";
      this.motion = null;
      this.motionHistory = [];
      this.previousSpeed = null;
      this.needsResync = false;
      this.filter = null;
      this.lastFrame = null;
      this.pending = null;
      this.road = null;
      this.selectedWay = null;
      this.roadPending = null;
      this.backendMatchKnown = false;
      this.backendWay = null;
      this.correction = [0, 0];
      this.visualYaw = 0;
      this.visualLaneWidth = null;
      this.visualLaneWay = null;
      this.shadow = (root.ShadowEvaluator && typeof root.ShadowEvaluator.ShadowEvaluator === "function") ? new root.ShadowEvaluator.ShadowEvaluator() : null;
      this.lastShadowReport = null;
      this.lastRoadAt = -Infinity;
      this.lastTrustedLaneAt = -Infinity;
      this.lastLaneOffset = null;
      this.lastLaneWay = null;
      this.deadReckonSec = 0;
      this.renderLat = 0;
      this.snapWeight = 0;
      this.displayBearing = null;
      this.lastSnapPos = null;
    }
    updateVehicleState(car, laneTelemetry, visionSnapshot) {
      this.vehicleState = car;
      this.laneTelemetry = laneTelemetry;
      if (this.shadow && visionSnapshot) this.shadow.setVisionSnapshot(visionSnapshot);
    }
    motionAt(stamp) {
      const h=this.motionHistory;if(!h.length)return null;
      let lo=0,hi=h.length-1;
      while(lo<hi){const mid=Math.floor((lo+hi)/2);if(h[mid].source_mono<stamp)lo=mid+1;else hi=mid;}
      const b=h[lo],a=h[Math.max(0,lo-1)];
      if(stamp<a.source_mono-.001)return null;
      if(stamp>b.source_mono){
        const age=stamp-b.source_mono;if(age>.15)return null;
        return {yaw:b.yaw_deg+b.yaw_rate_deg_s*age,speed:b.speed_mps};
      }
      if(b.source_mono-a.source_mono>.5)return null;
      const t=b.source_mono>a.source_mono?clamp((stamp-a.source_mono)/(b.source_mono-a.source_mono),0,1):0;
      return {yaw:a.yaw_deg+angleDeltaDeg(a.yaw_deg,b.yaw_deg)*t,speed:a.speed_mps+(b.speed_mps-a.speed_mps)*t};
    }
    headingAt(p, stamp, remember=false) {
      const base=this.motionAt(p.source_mono),current=this.motionAt(stamp);
      if(base&&current){
        const delta=angleDeltaDeg(base.yaw,current.yaw);
        if(remember)p.lastMotionDelta=delta;
        return (p.bearing+delta+3600)%360;
      }
      // Never calibrate relative yaw against a geographic heading from a
      // different instant. Wait for bracketing motion, or use the real pose.
      const delta=remember&&finite(p.lastMotionDelta)?p.lastMotionDelta:p.yaw_rate_deg_s*clamp(stamp-p.source_mono,0,.25);
      return (p.bearing+delta+3600)%360;
    }
    displacement(p, seconds) {
      const end=p.source_mono+seconds,times=[p.source_mono,...this.motionHistory.map(m=>m.source_mono).filter(t=>t>p.source_mono&&t<end),end];
      let east=0,north=0;
      for(let i=1;i<times.length;i++){
        const t0=times[i-1],t1=times[i],a=this.headingAt(p,t0)*RAD,b=this.headingAt(p,t1)*RAD;
        const angle=angleDelta(a,b),half=angle/2,scale=Math.abs(half)<1e-6?1:Math.sin(half)/half;
        const m0=this.motionAt(t0),m1=this.motionAt(t1),speed=m0&&m1?(m0.speed+m1.speed)/2:p.gps.speed_mps;
        const distance=speed*(t1-t0)*scale;
        east+=distance*Math.sin(a+half);north+=distance*Math.cos(a+half);
      }
      return [east,north];
    }
    geometryUpdate(p, now) {
      if (p && p.coordinate_system === "enu_m" && validGeo(p.origin) && Array.isArray(p.roads) && typeof p.geometry_id === "string") {
        if (p.roads.length > 160 || p.roads.reduce((n, r) => n + (Array.isArray(r == null ? void 0 : r.points) ? r.points.length : 0), 0) > 1e4 || p.roads.some((r) => !r || !Array.isArray(r.points) || r.points.length < 2 || r.points.length > 2048 || r.points.some((q) => !Array.isArray(q) || q.length !== 2 || !q.every(finite) || q.some((v) => Math.abs(v) > 600)))) {
          this.reason = "invalid road points";
          return false;
        }
        if (this.geometry && this.filter) {
          const d = enu(this.geometry.origin, p.origin);
          this.filter[0] += d[0];
          this.filter[1] += d[1];
        }
        this.geometry = p;
        if (this.shadow) this.shadow.setGeometry(p);
      }
      return this.poseUpdate(p, now);
    }
    poseUpdate(p, now) {
      var _a, _b, _c, _d;
      if (!p || !this.geometry) return false;
      const motion = p.display_motion;
      if ((motion == null ? void 0 : motion.available) && finite(motion.source_mono) && finite(motion.source_age_s) && motion.source_age_s >= 0 && motion.source_age_s <= 1.5 && finite(motion.speed_mps) && motion.speed_mps >= 0 && motion.speed_mps < 80 && finite(motion.yaw_deg) && (!this.motion || motion.source_mono > this.motion.source_mono)) {
        const elapsed = this.motion ? motion.source_mono - this.motion.source_mono : 0;
        const discontinuity=elapsed>0&&elapsed<=.5&&Math.abs(angleDeltaDeg(this.motion.yaw_deg,motion.yaw_deg))/elapsed>180;
        if(discontinuity){
          this.motionHistory=[];
          if(this.pose)delete this.pose.lastMotionDelta;
        }
        const rate = !discontinuity && elapsed > 0 && elapsed <= .5 ? clamp(angleDeltaDeg(this.motion.yaw_deg, motion.yaw_deg) / elapsed, -120, 120) : 0;
        this.motion = { ...motion, yaw_rate_deg_s: rate, received: now };
        this.motionHistory.push(this.motion);
        this.motionHistory=this.motionHistory.filter(m=>motion.source_mono-m.source_mono<=3).slice(-128);
      }
      if(p.gps_fresh===false)return false;
      const f = p.fused_dr;
      const hasFusedDr = (f == null ? void 0 : f.valid) === true && validGeo(f) && finite(f.source_mono) && finite(f.source_age_s) && f.source_age_s >= 0 && f.source_age_s < 2.5 && finite(f.heading_deg) && finite(f.speed_mps);
      const m = p.display_gps;
      const mcu = (m == null ? void 0 : m.available) === true && validGeo(m) && finite(m.source_mono) && finite(m.source_age_s) && m.source_age_s >= 0 && m.source_age_s < 2.5 && finite(m.accuracy_m) && m.accuracy_m > 0 && m.accuracy_m <= 15 && m.bus === 0;
      const gps = hasFusedDr ? { lat: f.lat, lon: f.lon, bearing_deg: f.heading_deg, speed_mps: f.speed_mps, accuracy_m: f.sigma_pos_m } : (mcu ? m : p.gps);
      const stamp = hasFusedDr ? f.source_mono : (mcu ? m.source_mono : p.source_mono);
      const age = hasFusedDr ? f.source_age_s : (mcu ? m.source_age_s : p.source_age_s);
      const source = hasFusedDr ? (f.source || "fused_dr") : (mcu ? "tesla_mcu_can" : "comma_gpsLocation");
      if (!validGeo(gps) || !finite(gps.bearing_deg) || !finite(gps.speed_mps) || gps.speed_mps < 0 || gps.speed_mps > 80 || !finite(stamp) || !finite(age) || age < 0 || age >= 2.5) return false;
      if (stamp <= ((_a = this.lastMono[source]) != null ? _a : -Infinity)) return false;
      const offset = enu(gps, this.geometry.origin), radius = Math.min(600, Math.max(100, this.geometry.radius_m || 480));
      if (Math.max(Math.abs(offset[0]), Math.abs(offset[1])) > radius + 20) return false;
      if (this.pose && source !== this.pose.source) {
        const oldAge = this.pose.source_age_s + (now - this.pose.received) / 1e3;
        if (source === "comma_gpsLocation" && oldAge < 2.0) return false;
        if (((_b = this.pending) == null ? void 0 : _b.source) !== source) this.pending = { source, stamp, count: 1 };
        else if (stamp > this.pending.stamp) {
          this.pending.stamp = stamp;
          this.pending.count++;
        }
        if (this.pending.count < 2 && !(source === "comma_gpsLocation" && oldAge >= 2.0)) return false;
      }
      let heading = this.heading;
      if (hasFusedDr || mcu || p.pose_contract === 'geographic_display_v2' || gps.speed_mps > 2 || heading === null) heading = gps.bearing_deg;
      else if(this.pose)heading=this.headingAt(this.pose,stamp);
      if (this.pose) {
        const elapsed = stamp - this.pose.source_mono, old = enu(this.pose.gps, this.geometry.origin);
        if (elapsed > 0 && elapsed < 5 && Math.hypot(offset[0] - old[0], offset[1] - old[1]) > Math.max(30, elapsed * 80)) return false;
      }
      this.lastMono[source] = stamp;
      this.pending = null;
      if (this.heading === null) this.heading = heading;
      const geoDt=this.pose?stamp-this.pose.source_mono:0;
      const geoDelta=this.pose?angleDeltaDeg(this.pose.bearing,heading):0;
      const geoRate=geoDt>0&&geoDt<=1&&Math.abs(geoDelta)<60?clamp(geoDelta/geoDt,-90,90):0;
      this.pose = { gps: { ...gps }, yaw_rate_deg_s:geoRate, source_mono: stamp, source_age_s: age, received: now, source, headingSource: hasFusedDr ? "fused_dr_yaw" : (mcu ? "mcu_vehicle_heading" : "gps_course"), bearing: heading, layer: ((_c = this.road) == null ? void 0 : _c.layer) || ((_d = this.pose) == null ? void 0 : _d.layer) || 0, accuracy_m: hasFusedDr ? f.sigma_pos_m : (mcu ? m.accuracy_m : null) };
      if (Object.prototype.hasOwnProperty.call(p,'map_valid') || Object.prototype.hasOwnProperty.call(p,'matched_way_id')) {
        if (p.map_status === 'pose_ahead_of_map_match') {
          // Backend map context is merely lagging Tesla display pose (>0.5s).
          // Keep using the local curved-polyline matcher instead of wiping road lock.
          this.backendMatchKnown = false;
          this.backendWay = null;
        } else {
          this.backendMatchKnown = true;
          this.backendWay = p.map_valid === true && p.map_status === 'ok' && !p.path_ambiguous && p.matched_way_id != null ? String(p.matched_way_id) : null;
        }
      }
      this.matchRoad(offset, heading, now / 1e3);
      if (!this.filter) this.filter = offset.slice();
      if (this.shadow) {
        const budget = (mcu && finite(m.accuracy_m) && m.accuracy_m > 0) ? clamp(m.accuracy_m + age * Math.max(0, gps.speed_mps || 0) * 0.25, 3.5, 25.0) : 6.0;
        const rep = this.shadow.evaluate({
          nowS: stamp,
          origin: this.geometry.origin,
          mcuGps: mcu ? m : null,
          commaGps: validGeo(p.gps) ? p.gps : null,
          primaryFix: gps,
          speedMps: finite(gps.speed_mps) ? gps.speed_mps : 0,
          headingDeg: heading,
          errorBudgetM: budget,
          source,
          fusedDr: hasFusedDr ? f : null,
          nooShadow: p.easy_trip || null,
        });
        rep.backendWay = this.backendMatchKnown ? this.backendWay : null;
        this.lastShadowReport = rep;
      }
      this.reason = this.road ? "visual road alignment" : "raw position \xB7 road uncertain";
      return true;
    }
    _smoothSegBearing(pts, segIdx, u, segLen, segBearing, forward, oneway, onewayReverse) {
      const blendM = 6.0;
      const dirBearing = (i) => {
        const p = pts[i - 1], q = pts[i], dx = q[0] - p[0], dy = q[1] - p[1];
        if (Math.hypot(dx, dy) < 0.1) return null;
        let b = Math.atan2(dx, dy) / RAD + (onewayReverse ? 180 : 0);
        if (!oneway && !forward) b += 180;
        return b;
      };
      const distStart = u * segLen;
      const distEnd = (1 - u) * segLen;
      if (distStart < blendM) {
        const nbIdx = forward ? segIdx - 1 : segIdx + 1;
        if (nbIdx >= 1 && nbIdx < pts.length) {
          const nb = dirBearing(nbIdx);
          if (nb !== null) {
            const delta = angleDeltaDeg(segBearing, nb);
            if (Math.abs(delta) < 55) {
              const w = 0.5 * (1 - distStart / blendM);
              return (segBearing + delta * w + 360) % 360;
            }
          }
        }
      } else if (distEnd < blendM) {
        const nbIdx = forward ? segIdx + 1 : segIdx - 1;
        if (nbIdx >= 1 && nbIdx < pts.length) {
          const nb = dirBearing(nbIdx);
          if (nb !== null) {
            const delta = angleDeltaDeg(segBearing, nb);
            if (Math.abs(delta) < 55) {
              const w = 0.5 * (1 - distEnd / blendM);
              return (segBearing + delta * w + 360) % 360;
            }
          }
        }
      }
      return (segBearing + 360) % 360;
    }
    _projectRoads(xy, bearing, restrictWay = null, maxNewDist = 14, maxSameDist = 22) {
      let best = null;
      const layers = /* @__PURE__ */ new Map();
      const useRestrict = restrictWay !== null;
      for (const road of this.geometry.roads) {
        if (road.is_parking) continue;
        const wayStr = String(road.way_id);
        if (useRestrict && wayStr !== restrictWay) continue;
        const pts = road.points;
        for (let i = 1; i < pts.length; i++) {
          const p = pts[i - 1], q = pts[i], dx = q[0] - p[0], dy = q[1] - p[1], l = Math.hypot(dx, dy);
          if (l < 0.1) continue;
          const fwdB = Math.atan2(dx, dy) / RAD + (road.oneway_reverse ? 180 : 0);
          let b = fwdB, err = Math.abs(angleDeltaDeg(bearing, b)), forward = true;
          if (!road.oneway && err > 90) {
            b += 180;
            err = 180 - err;
            forward = false;
          }
          if (err > 55) continue;
          const u = clamp(((xy[0] - p[0]) * dx + (xy[1] - p[1]) * dy) / (l * l), 0, 1);
          const center = [p[0] + u * dx, p[1] + u * dy];
          const distance = Math.hypot(xy[0] - center[0], xy[1] - center[1]);
          const isSameWay = this.selectedWay && wayStr === this.selectedWay;
          if (distance > (isSameWay ? maxSameDist : maxNewDist)) continue;
          const score = distance + err * 0.12 - (isSameWay ? 2.5 : 0);
          const layer = road.layer || 0;
          if (!layers.has(layer) || score < layers.get(layer)) layers.set(layer, score);
          if (!best || score < best.score) {
            const smoothB = this._smoothSegBearing(pts, i, u, l, b, forward, !!road.oneway, !!road.oneway_reverse);
            best = {
              score, distance, center, bearing: smoothB, rawBearing: (b + 360) % 360,
              width: clamp(Number(road.width_m) || 5.5, 2.5, 34), lanes: road.lanes_mapped,
              highway: road.highway, oneway: !!road.oneway, way: wayStr, layer,
              lanesForward: road.lanes_forward, lanesBackward: road.lanes_backward,
              forward: Math.abs(angleDeltaDeg(bearing, Math.atan2(dx, dy) / RAD)) < 90,
            };
          }
        }
      }
      return { best, layers };
    }
    matchRoad(xy, bearing, stampSec) {
      var _a;
      const holdActive = this.road && stampSec - this.lastRoadAt <= 5.0;
      if (this.backendMatchKnown && this.backendWay === null) {
        if (!holdActive) this.road = null;
        return;
      }
      // Prefer backend way when fresh, but fall back to full geometry so way splits
      // and curves never drop road lock mid-turn.
      let { best, layers } = this._projectRoads(xy, bearing, this.backendMatchKnown ? this.backendWay : null, 14, 22);
      if (!best && this.backendMatchKnown && this.backendWay) {
        ({ best, layers } = this._projectRoads(xy, bearing, null, 14, 22));
      }
      if (!best || [...layers].some(([layer, score]) => layer !== best.layer && score - best.score < 3)) {
        if (!holdActive) this.road = null;
        return;
      }
      if (this.selectedWay && best.way !== this.selectedWay) {
        // Connected way continuation across a curve/split confirms faster if close & aligned.
        const fastContinuation = best.distance <= 8 && Math.abs(angleDeltaDeg(bearing, best.bearing)) <= 25;
        if (((_a = this.roadPending) == null ? void 0 : _a.way) !== best.way) this.roadPending = { way: best.way, stamp: stampSec, count: fastContinuation ? 2 : 1 };
        else if (stampSec > this.roadPending.stamp) {
          this.roadPending.stamp = stampSec;
          this.roadPending.count++;
        }
        if (this.roadPending.count < 2) {
          if (!holdActive) this.road = null;
          return;
        }
      }
      this.road = best;
      this.selectedWay = best.way;
      this.lastRoadAt = stampSec;
      this.roadPending = null;
      this.pose.layer = best.layer;
    }
    frame(now) {
      const p = this.pose;
      if (!p || !this.geometry) return { valid: false, reason: this.reason, geometry: this.geometry };
      const nowSec = now / 1e3;
      const age = p.source_age_s + (now - p.received) / 1e3;
      const motion = this.motion, ma = motion ? motion.source_age_s + (now - motion.received) / 1e3 : Infinity;
      const live = ma <= 2.0;
      const maxDrAge = live ? 20.0 : 4.0;
      if (age < 0 || age > maxDrAge) {
        this.lastFrame = now;
        this.needsResync = true;
        this.deadReckonSec = 0;
        return { valid: false, reason: live ? "GPS stale >20s \xB7 cached map only" : "GPS stale \xB7 cached map only", geometry: this.geometry };
      }
      this.deadReckonSec = age >= 2.5 ? age : 0;
      const firstFrame = this.lastFrame === null;
      const elapsed = firstFrame ? 0 : Math.max(0, (now - this.lastFrame) / 1e3);
      this.lastFrame = now;
      const dt = Math.min(elapsed, 0.25), previousHeading = this.heading;
      const speed = live ? motion.speed_mps : p.gps.speed_mps;
      const target = enu(p.gps, this.geometry.origin), advance = this.displacement(p, Math.min(age, 2.5));
      target[0] += advance[0]; target[1] += advance[1];
      const heading = this.headingAt(p, p.source_mono + age, true);
      if (speed > 0.2 || this.heading === null) this.heading = heading;
      // Follow measured heading changes along an arc. Never lock the map OFF
      // waiting for an <0.5s fix after a brief browser stall — Tesla GPS age is ~0.6-1.8s.
      if (elapsed > 0.5 || this.needsResync) {
        if (!this.filter || age <= 2.5) this.filter = target.slice();
        this.needsResync = false;
      } else if (firstFrame) {
        this.filter = target.slice();
      } else if (elapsed > 0) {
        const turn = angleDelta(previousHeading * RAD, this.heading * RAD), half = turn / 2;
        const scale = Math.abs(half) < 1e-6 ? 1 : Math.sin(half) / half;
        const distance = (this.previousSpeed === null ? speed : (this.previousSpeed + speed) / 2) * elapsed * scale;
        this.filter[0] += distance * Math.sin(previousHeading * RAD + half);
        this.filter[1] += distance * Math.cos(previousHeading * RAD + half);
        const gain = age <= 2.5 ? 1 - Math.exp(-elapsed / 1.4) : 0, limit = Math.max(0.02, elapsed * 3);
        const innovation = [target[0] - this.filter[0], target[1] - this.filter[1]];
        const roadLocked = !!this.road && (!this.backendMatchKnown || this.backendWay === null || this.road.way === this.backendWay);
        const dualLaneNow = !!(this.laneTelemetry && this.laneTelemetry.lanePairReliable);
        if (roadLocked && dualLaneNow) this.lastTrustedLaneAt = now;
        const laneGrace = roadLocked && (now - this.lastTrustedLaneAt <= 2500);
        const trustedLane = live && roadLocked && (dualLaneNow || laneGrace);
        if (age > 2.5 && live) {
          // Wheel speed + livePose yaw own the arc during slow GPS; do not pull back.
        } else if (trustedLane) {
          const a = this.heading * RAD, forward = [Math.sin(a), Math.cos(a)], right = [Math.cos(a), -Math.sin(a)];
          const along = clamp((innovation[0] * forward[0] + innovation[1] * forward[1]) * gain, -limit, limit);
          const across = clamp((innovation[0] * right[0] + innovation[1] * right[1]) * gain, -elapsed * 0.10, elapsed * 0.10);
          for (let i = 0; i < 2; i++) this.filter[i] += forward[i] * along + right[i] * across;
        } else {
          for (let i = 0; i < 2; i++) this.filter[i] += clamp(innovation[i] * gain, -limit, limit);
        }
      }
      this.previousSpeed = speed;

      // LIVE CURVED-ROAD PROJECTION (30 Hz): never use a stale straight tangent from
      // the last GPS fix! Re-project onto the actual polyline every frame so curves
      // stay dead-center in the proper lane with smooth interpolated bearing.
      // Search all roads (same-way -2.5m hysteresis prevents chatter while allowing
      // seamless handoff across mid-curve OSM way splits instead of clinging to an endpoint).
      let rLive = null;
      if (this.geometry && this.filter) {
        const proj = this._projectRoads(this.filter, this.heading, null, 14, 22).best;
        if (proj && Math.abs(angleDeltaDeg(this.heading, proj.bearing)) < 32 && proj.distance <= 14) {
          rLive = proj;
          if (proj.way !== this.selectedWay && proj.distance <= 10 && Math.abs(angleDeltaDeg(this.heading, proj.bearing)) <= 25) {
            this.selectedWay = proj.way;
          }
          this.road = proj;
          this.lastRoadAt = nowSec;
        } else if (this.road && nowSec - this.lastRoadAt > 5.0) {
          this.road = null;
        }
      }

      let laneReason = "lane unknown";
      const telemetry = this.laneTelemetry;
      let targetLat = null;
      let renderOffset = this.filter.slice();
      let r = rLive;
      if (r && (age < 2.5 || (live && age <= 20.0)) && Math.abs(angleDeltaDeg(this.heading, r.bearing)) < 30) {
        let lane = null, osmLane = false;
        if (!r.oneway && (r.lanes === 2 || (!r.lanes && r.width >= 4.5 && r.width <= 9.5 && ["residential", "tertiary", "secondary", "primary", "unclassified"].includes(r.highway)))) {
          lane = r.width / 4;
        } else if (r.oneway && r.lanes === 1) {
          lane = 0;
        } else if (Number.isInteger(r.lanes) && r.lanes >= 2) {
          const w = r.width / r.lanes;
          const travelCount = r.oneway ? r.lanes : r.forward ? r.lanesForward : r.lanesBackward;
          const count = Number.isInteger(travelCount) ? travelCount : !r.oneway && r.lanes % 2 === 0 ? r.lanes / 2 : null;
          if (count === 1) lane = r.width / 2 - w / 2;
          else if (count > 1 && (telemetry == null ? void 0 : telemetry.roadCenterReliable)) {
            const centers = Array.from({ length: count }, (_, i) => r.width / 2 - w * (i + 0.5));
            const nearest = centers.reduce((a2, b2) => Math.abs(b2 - telemetry.roadCenterOffsetM) < Math.abs(a2 - telemetry.roadCenterOffsetM) ? b2 : a2);
            if (Math.abs(nearest - telemetry.roadCenterOffsetM) < w * 0.45) lane = nearest;
          } else if (r.oneway && (telemetry == null ? void 0 : telemetry.laneAvailable)) {
            if (telemetry.leftAdjacent && !telemetry.rightAdjacent) lane = r.width / 2 - w / 2;
            else if (telemetry.rightAdjacent && !telemetry.leftAdjacent) lane = -r.width / 2 + w / 2;
          }
        } else if (!r.oneway) {
          // Unknown lane count on two-way road: default gently to right half center
          lane = clamp(r.width / 4, 1.2, 2.2);
        }
        osmLane = lane !== null;
        if (lane === null && (telemetry == null ? void 0 : telemetry.roadCenterReliable)) {
          lane = telemetry.roadCenterOffsetM;
        }
        if (lane !== null) {
          if (osmLane && telemetry && telemetry.lanePairReliable) {
            targetLat = clamp(lane + clamp(telemetry.inLaneOffsetM, -0.9, 0.9), -r.width / 2 + 0.8, r.width / 2 - 0.8);
            this.lastLaneOffset = targetLat;
            this.lastLaneWay = r.way;
            laneReason = "OSM lane + vision offset";
          } else if (this.lastLaneWay === r.way && this.lastLaneOffset !== null && now - this.lastTrustedLaneAt <= 2500) {
            targetLat = this.lastLaneOffset;
            laneReason = "lane hold (curve/dip)";
          } else {
            targetLat = clamp(lane, -r.width / 2 + 0.8, r.width / 2 - 0.8);
            this.lastLaneOffset = targetLat;
            this.lastLaneWay = r.way;
            laneReason = osmLane ? "OSM curve lane lock" : "vision road-edge estimate";
          }
        } else if (this.lastLaneWay === r.way && this.lastLaneOffset !== null && now - this.lastTrustedLaneAt <= 2500) {
          targetLat = this.lastLaneOffset;
          laneReason = "lane hold (brief dip)";
        }
      }

      const snapDt = firstFrame ? 0 : Math.min(Math.max(dt, 0.001), 0.1);
      if (r && targetLat !== null) {
        const latGain = firstFrame ? 1 : 1 - Math.exp(-snapDt / 0.35);
        this.renderLat = firstFrame ? targetLat : this.renderLat + clamp((targetLat - this.renderLat) * latGain, -1.8 * snapDt, 1.8 * snapDt);
        const wGain = firstFrame ? 1 : 1 - Math.exp(-snapDt / 0.45);
        this.snapWeight = clamp(this.snapWeight + wGain * (1 - this.snapWeight), 0, 1);
        const rb = r.bearing * RAD, right = [Math.cos(rb), -Math.sin(rb)];
        const snapped = [r.center[0] + right[0] * this.renderLat, r.center[1] + right[1] * this.renderLat];
        renderOffset = [
          this.filter[0] + (snapped[0] - this.filter[0]) * this.snapWeight,
          this.filter[1] + (snapped[1] - this.filter[1]) * this.snapWeight,
        ];
        this.lastSnapPos = snapped;
      } else {
        const wGain = 1 - Math.exp(-snapDt / 0.40);
        this.snapWeight = clamp(this.snapWeight * (1 - wGain), 0, 1);
        if (this.snapWeight > 0.01 && this.lastSnapPos) {
          renderOffset = [
            this.filter[0] + (this.lastSnapPos[0] - this.filter[0]) * this.snapWeight,
            this.filter[1] + (this.lastSnapPos[1] - this.filter[1]) * this.snapWeight,
          ];
        }
      }

      // Smooth map rotation: fuse high-rate livePose relative yaw gently with the
      // vertex-interpolated curved road tangent. NO laneYawDeg chord whipping in curves!
      let targetBearing = this.heading;
      if (r && this.snapWeight > 0.05) {
        const yawAlignErr = clamp(angleDeltaDeg(this.heading, r.bearing), -12, 12);
        targetBearing = (this.heading + yawAlignErr * this.snapWeight + 360) % 360;
      }
      if (this.displayBearing === null || firstFrame || elapsed > 0.5) {
        this.displayBearing = targetBearing;
      } else {
        const bGain = 1 - Math.exp(-snapDt / 0.18);
        const bDelta = angleDeltaDeg(this.displayBearing, targetBearing);
        const maxRate = 65 * snapDt;
        this.displayBearing = (this.displayBearing + clamp(bDelta * bGain, -maxRate, maxRate) + 360) % 360;
      }
      const aligned = !!(r && this.snapWeight >= 0.5);
      this.visualYaw = angleDeltaDeg(this.heading, this.displayBearing);
      return { valid: true, offset: renderOffset, bearing: this.displayBearing,
        geographicBearing: this.heading, displayLaneAligned: aligned, displayYawCorrectionDeg: this.visualYaw,
        matchedWay: r ? r.way : null,
        trafficRoad: r && this.backendMatchKnown && this.backendWay === r.way && age < 2.5 &&
          r.distance <= 8 && Math.abs(angleDeltaDeg(this.heading, r.bearing)) <= 25
          ? { oneway: r.oneway === true, twoWayTwoLane: r.oneway === false && r.lanes === 2 } : null,
        displayLaneWidthM: null, layer: r ? r.layer : p.layer, age, deadReckonSec: this.deadReckonSec, geometry: this.geometry, source: p.source, headingSource: live ? "livePose relative yaw" : p.headingSource, matchTrusted: !!r, accuracy_m: p.accuracy_m, reason: this.reason, laneReason, coasting: age >= 2.5, shadowReport: this.lastShadowReport };
    }
  }
  MapAnchor.displayRevision='vehicle_pose_continuity_v4';
  function withExperimental(data, supplied, elapsedMs, enabled) {
    const off = { available: false, reason: enabled ? "waiting_pixel_scene" : "off" };
    if (!enabled) return { ...data, experimental: off };
    const s = supplied || off;
    const ttl = finite(s.ttl_ms) ? clamp(s.ttl_ms, 1200, 2600) : 1800;
    if (s.available !== true || !finite(s.age_ms) || s.age_ms < 0 || s.age_ms + elapsedMs >= ttl) return { ...data, experimental: { ...off, reason: s.available ? "pixel_scene_stale" : s.reason } };
    const vertices = Array.isArray(s.vertices) ? s.vertices : [];
    const triangles = Array.isArray(s.triangles) ? s.triangles : [];
    if (vertices.length > 2048 || triangles.length > 512 || !vertices.every(point) || !triangles.every((t) => Array.isArray(t) && t.length === 3 && t.every((i) => Number.isInteger(i) && i >= 0 && i < vertices.length))) return { ...data, experimental: { ...off, reason: "invalid_pixel_mesh" } };
    const gridFresh = (finite(s.scene_age_ms) ? s.scene_age_ms : s.age_ms) + elapsedMs < ttl;
    const experimental = { ...s, vertices: gridFresh ? vertices : [], triangles: gridFresh ? triangles : [], features: (s.features || []).slice(0, 96).filter((f) => ["curb_candidate", "marking"].includes(f.kind) && finite(f.confidence) && f.confidence >= 0.6 && Array.isArray(f.pts) && f.pts.length === 2 && f.pts.every(point)), depth_points: (s.depth_points || []).filter(point).slice(0, 300) };
    const ds = s.depth_surface || { vertices: [], triangles: [] };
    const meshValid = Array.isArray(ds.vertices) && ds.vertices.length <= 2048 && ds.vertices.every(point) && Array.isArray(ds.triangles) && ds.triangles.length <= 1024 && ds.triangles.every((t) => Array.isArray(t) && t.length === 3 && t.every((i) => Number.isInteger(i) && i >= 0 && i < ds.vertices.length));
    experimental.depth_surface = gridFresh && meshValid ? ds : { vertices: [], triangles: [] };
    if (!gridFresh) {
      experimental.features = [];
      experimental.depth_points = [];
    }
    const objects = data.objects.slice();
    let linked = 0, rejected = 0;
    const actorAge = finite(s.object_age_ms) ? s.object_age_ms : s.age_ms;
    for (const o of (actorAge + elapsedMs < 1200 ? s.objects || [] : []).slice(0, 32)) {
      if (![o.x, o.z, o.up, o.confidence, o.uncertainty].every(finite) || o.z <= 1.2 || o.z > 75 || Math.abs(o.x) > 22 || o.confidence < 0.20 || o.uncertainty > 16) {
        rejected++;
        continue;
      }
      const match = objects.find((b) => Math.abs(b.z - o.z) < Math.max(3.5, o.z * 0.15) && Math.abs(b.x - o.x) < 2.2);
      if (match) {
        linked++;
        if (finite(o.heading) && o.headingConfidence >= 0.55 && (!match.heading || match.headingSource === "road_prior")) {
          match.heading = o.heading;
          match.headingSource = o.headingSource || "monocular_orientation";
          match.headingConfidence = o.headingConfidence;
        }
        continue;
      }
      const at = (idx) => {
        const l = (data.lines || []).find((l2) => l2.idx === idx && l2.confidence >= 0.55);
        if (!l) return null;
        for (let i = 1; i < l.pts.length; i++) {
          const a = l.pts[i - 1], b = l.pts[i];
          if (o.z >= a[0] && o.z <= b[0] && b[0] > a[0]) return a[1] + (b[1] - a[1]) * (o.z - a[0]) / (b[0] - a[0]);
        }
        return null;
      };
      const left = at(1), right = at(2), margin = Math.min(0.5, o.uncertainty * 0.25);
      let laneContext = "unresolved";
      if (left !== null && right !== null && left < right) {
        if (o.x - margin >= left && o.x + margin <= right) laneContext = "ego lane (estimated)";
        else if (o.x + margin < left) laneContext = "left of ego lane";
        else if (o.x - margin > right) laneContext = "right of ego lane";
      }
      objects.push({ ...o, laneContext, source: "pixel-experimental", heading: finite(o.heading) && o.headingConfidence >= 0.6 ? o.heading : roadTangentDegAt(data.path, o.z), headingSource: o.headingConfidence >= 0.6 ? o.headingSource : "road_prior", headingConfidence: o.headingConfidence >= 0.6 ? o.headingConfidence : 0.25, trackState: "experimental", observedAge: actorAge, inferred: true });
    }
    experimental.linked = linked;
    experimental.display_rejected = rejected;
    experimental.high_speed = s.high_speed === true || (data.speed || 0) > 17.88;
    return { ...data, objects, unlocatedPixel: Math.max(0, (data.unlocatedPixel || 0) - (s.objects || []).length), experimental };
  }
  // Browser-only map memory. It never creates a live GPS fix or retains actors.
  class MapViewMemory {
    constructor(storage, key = 'nap-last-map-view-v1') {
      this.storage=storage;this.key=key;this.entry=null;this.dirty=false;this.lastWrite=-Infinity;
      try{const raw=storage&&storage.getItem(key);if(raw&&raw.length<=262144){const value=JSON.parse(raw);if(this.valid(value,Date.now()))this.entry={...value,geometry:this.geometry(value.geometry)};}}catch(error){}
    }
    geometry(g) {
      if(!g||!Array.isArray(g.roads)||!g.roads.length||typeof g.geometry_id!=='string'||g.geometry_id.length>160)return null;
      const check=new MapAnchor();check.geometryUpdate(g,0);if(check.geometry!==g)return null;
      const feature=p=>p&&Array.isArray(p.xy)&&p.xy.length===2&&p.xy.every(v=>finite(v)&&Math.abs(v)<=600);
      return {coordinate_system:'enu_m',origin:g.origin,radius_m:clamp(Number(g.radius_m)||480,100,600),geometry_id:g.geometry_id,roads:g.roads,
        controls:(Array.isArray(g.controls)?g.controls:[]).filter(feature).slice(0,32),junctions:(Array.isArray(g.junctions)?g.junctions:[]).filter(feature).slice(0,48),
        attribution:typeof g.attribution==='string'?g.attribution.slice(0,220):'© OpenStreetMap contributors'};
    }
    valid(value,wall) {
      if(!value||value.v!==1||!finite(value.observed_at)||wall-value.observed_at < -1000||wall-value.observed_at>30*86400000)return false;
      const v=value.view;if(!v||!Array.isArray(v.offset)||v.offset.length!==2||!v.offset.every(x=>finite(x)&&Math.abs(x)<=620)||!finite(v.bearing)||!Number.isInteger(v.layer)||Math.abs(v.layer)>8)return false;
      return !!this.geometry(value.geometry);
    }
    remember(frame,wall,mono) {
      if(!frame||!finite(frame.age)||frame.age<0||frame.age>30*86400)return false;
      const geometry=this.geometry(frame.geometry);if(!geometry)return false;
      const value={v:1,observed_at:wall-frame.age*1000,geometry,view:{offset:frame.offset.slice(),bearing:frame.bearing,layer:frame.layer||0}};
      if(!this.valid(value,wall)||JSON.stringify(value).length>262144)return false;
      this.entry=value;this.dirty=true;
      if(mono-this.lastWrite>=10000)this.flush(mono);
      return true;
    }
    capture(frame,wall=Date.now(),mono=0) {
      return !!(frame&&frame.valid&&frame.age<=2.5&&this.remember(frame,wall,mono));
    }
    seed(payload,wall=Date.now(),mono=0) {
      // Existing server context may already contain a historical fix offroad.
      // Use it only for a frozen view; do not pass it back into MapAnchor.
      const g=this.geometry(payload),gps=payload&&payload.gps,age=payload&&payload.source_age_s;
      if(!g||!validGeo(gps)||!finite(gps.bearing_deg)||!finite(age)||age<0||age>30*86400)return false;
      const observed=wall-age*1000;if(this.entry&&observed<=this.entry.observed_at+3000)return false;
      const offset=enu(gps,g.origin);if(offset.some(v=>Math.abs(v)>g.radius_m+20))return false;
      return this.remember({geometry:g,offset,bearing:gps.bearing_deg,layer:0,age},wall,mono);
    }
    frame(wall=Date.now()) {
      const e=this.entry;if(!e||wall-e.observed_at< -1000||wall-e.observed_at>30*86400000)return null;
      return {valid:false,cached:true,geometry:e.geometry,offset:e.view.offset.slice(),bearing:e.view.bearing,layer:e.view.layer,
        observed_at:e.observed_at,age:Math.max(0,(wall-e.observed_at)/1000),reason:'last_known_location'};
    }
    flush(mono=0) {
      if(!this.dirty||!this.entry)return;
      this.lastWrite=mono;
      try{if(this.storage)this.storage.setItem(this.key,JSON.stringify(this.entry));this.dirty=false;}catch(error){}
    }
  }
  class SceneHealth {
    constructor() {
      this.lastGood = null;
      this.connected = false;
    }
    update(state, elapsed, now) {
      const p = state.perception || {}, s = state.experimental_pixel_scene || {};
      const age = finite(p.receive_age_ms) ? p.receive_age_ms + elapsed : Infinity;
      const geometryFresh = s.available === true && finite(s.age_ms) && s.age_ms + elapsed < 1200;
      if (age < 1500 || geometryFresh) {
        this.lastGood = now;
        this.connected = true;
      } else if (this.lastGood === null || now - this.lastGood > 2500) this.connected = false;
      const error = s.reason && s.reason !== "estimated_pixel_scene" && s.reason !== "detector_only_estimate" ? s.reason : null;
      return { connected: this.connected, phase: geometryFresh ? "active" : this.connected ? "delayed" : "offline", reason: error, ageMs: age };
    }
  }
  function cameraPreset(mode) {
    if (mode === "top") return { position: [0, 62, 10], target: [0, 0, 10], up: [0, 0, 1] };
    return mode === "free" ? { position: [0, 8.5, -13.5], target: [0, 1, 16], up: [0, 1, 0] } : { position: [0, 9, -17], target: [0, 0.8, 11], up: [0, 1, 0] };
  }
  function depthFrame(s, elapsed) {
    const d = (s == null ? void 0 : s.depth) || {};
    const age = d.age_ms + elapsed;
    if (!d.available || !finite(age) || age < 0 || age >= (finite(d.ttl_ms) ? clamp(d.ttl_ms, 1200, 2600) : 1800)) return { available: false, reason: d.reason || "depth_model_off" };
    const p = d.preview;
    if (!p || !Number.isInteger(p.w) || !Number.isInteger(p.h) || p.w < 4 || p.h < 4 || p.w > 64 || p.h > 36 || !Array.isArray(p.values) || p.values.length !== p.w * p.h || !p.values.every((v) => Number.isInteger(v) && v >= 0 && v <= 255)) return { available: false, reason: "invalid_depth_preview" };
    return { ...d, age_ms: age };
  }
// Presentation memory only. Sequence numbers, not draw frames, supply evidence.
class ActorMemory{
 constructor(){this.rows=new Map();this.scope=null;this.sequence=null;}
 clear(){this.rows.clear();this.scope=null;this.sequence=null;}
 observe(objects,sequence,now,scope){
  if(scope!==this.scope){this.clear();this.scope=scope;}
  if(typeof sequence!=='function'){if(sequence===this.sequence)return;this.sequence=sequence;}
  for(const observation of objects){
   const fallback = observation.source === 'radar' || observation.source === 'model';
   const associated = (fallback || observation.leadId) && [...this.rows].find(([id, row]) =>
     (fallback ? row.object.leadId === observation.id : id === observation.leadId || row.object.visionId === observation.id)
     && Math.abs(row.object.x-observation.x)<.85 && Math.abs(row.object.z-observation.z)<3);
   const input = associated
     ? {...observation,id:associated[0],leadId:observation.leadId||observation.id,visionId:fallback?associated[1].object.visionId:observation.id}
     : observation;
   const evidence = typeof sequence==='function' ? sequence(observation) : null;
   const age=Math.max(0,Number.isFinite(input.last_seen_age_ms)?input.last_seen_age_ms:Number.isFinite(input.observation_age_ms)?input.observation_age_ms:0);
   if(age>=1000)continue;
   let r=this.rows.get(input.id);const newTrack=!r;
   if(!r){r={label:input.label,dimensions:input.dimensions,first:now,last:now-age,object:input,trusted:null,pending:null,flip:null};this.rows.set(input.id,r);}
   // A recycled ID after a large discontinuity is a new object, never a tween.
   if(!newTrack&&Array.isArray(input.position)&&Array.isArray(r.object.position)&&Math.hypot(...input.position.map((v,i)=>v-r.object.position[i]))>Math.max(8,(now-r.last)/1000*65)){
    continue;
   }
   if(evidence!==null&&evidence===r.evidence)continue;
   r.evidence=evidence;
   if(input.label===r.label || (fallback && r.label!=='unknown'))r.pending=null;
   else if(!fallback && r.label==='unknown'){r.label=input.label;r.pending=null;}
   else if((input.confidence==null||input.confidence>=.65)&&age<150){
    if(r.pending&&r.pending.label===input.label)r.pending.count++;
    else r.pending={label:input.label,count:1,at:now};
    if(r.pending.count>=3&&now-r.pending.at>=400){r.label=input.label;r.dimensions=input.dimensions;r.pending=null;}
   }else r.pending=null;
   if(input.label===r.label&&input.dimensions)r.dimensions=input.dimensions;
   const source=input.orientation_source||input.headingSource;
   const confidence=input.orientation_confidence==null?input.headingConfidence:input.orientation_confidence;
   const trusted=source==='tracked_motion'||['motion','pose','keypoints','orientation_model'].includes(source)&&confidence>=.6;
   if(trusted&&Number.isFinite(input.yaw)){
    const h=Number.isFinite(input.world_yaw)?input.world_yaw:input.yaw;
    const previous=r.trusted&&Number.isFinite(r.trusted.world_yaw)?r.trusted.world_yaw:r.trusted&&r.trusted.yaw;
    const flip=previous!=null&&Math.abs(Math.atan2(Math.sin(h-previous),Math.cos(h-previous)))>Math.PI*2/3;
    if(flip){
     if(r.flip&&Math.abs(Math.atan2(Math.sin(h-r.flip.heading),Math.cos(h-r.flip.heading)))<.5)r.flip.count++;
     else r.flip={heading:h,count:1,at:now};
     if(r.flip.count>=2&&now-r.flip.at>=120){r.trusted={yaw:input.yaw,world_yaw:input.world_yaw,source};r.flip=null;}
    }else{r.trusted={yaw:input.yaw,world_yaw:input.world_yaw,source};r.flip=null;}
   }
   let axis=input.yaw;
   if(!r.trusted&&Number.isFinite(axis)&&Number.isFinite(r.object.yaw)){
    const delta=Math.atan2(Math.sin(axis-r.object.yaw),Math.cos(axis-r.object.yaw));
    if(Math.abs(delta)>Math.PI/2)axis+=Math.PI;
   }
   r.last=Math.max(r.last,now-age);
   r.object={...input,yaw:axis,label:r.label,dimensions:r.dimensions,directionKnown:!!r.trusted,
    ...(r.trusted?{yaw:r.trusted.yaw,world_yaw:r.trusted.world_yaw,orientation_source:r.trusted.source}:{})};
  }
  while(this.rows.size>64)this.rows.delete(this.rows.keys().next().value);
 }
 sample(now){
  const out=[];
  for(const[id,r]of this.rows){const age=Math.max(0,now-r.last);if(age>=1000){this.rows.delete(id);continue;}
   out.push({...r.object,presentationAgeMs:age,presentationOpacity:Math.max(0,Math.min(1,(1000-age)/300)),presentationEstimated:age>150});
  }
  return out;
 }
}

// Camera-relative traffic does not require a geographic map anchor.
// Cached roads must not imply that live video was captured at that location.
function trafficLayerState(liveAnchor, savedAvailable, recentTraffic, overlaysEnabled, relativeSessionActive=false) {
 const relativeOnly = !liveAnchor && (recentTraffic || relativeSessionActive) && overlaysEnabled;
 return {relativeOnly, showSaved: !!savedAvailable && !relativeOnly,
  showTraffic: !!overlaysEnabled && (!!liveAnchor || relativeOnly)};
}
const api = { computeLaneTelemetry, trafficLayerState, ActorMemory, laneTraffic, cameraPreset, depthFrame, SceneHealth, withExperimental, normalize, renderPoint, category, point, elevation, groundHeight, displayGroundHeight, roadDisplayData, angleDelta, MapAnchor, MapViewMemory, enu, enuToRender };
  root.SceneCore = api;
  if (typeof module !== "undefined") module.exports = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
