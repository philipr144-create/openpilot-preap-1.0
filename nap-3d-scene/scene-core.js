/* NAP FSD v13 SceneCore: Lane-Snapped Map Fusion, CAN Dead-Reckoning & Road Edge Extraction */
(function(root){
'use strict';
const finite = Number.isFinite;
const clamp = (v,a,b) => Math.min(b,Math.max(a,v));
const EARTH = 6371000, RAD = Math.PI / 180, DEG = 180 / Math.PI;
const WHEELBASE_M = 2.959, STEER_RATIO = 14.2;

function point(p){
  return Array.isArray(p) && p.length >= 2 && finite(p[0]) && finite(p[1]) &&
         Math.abs(p[0]) <= 250 && Math.abs(p[1]) <= 100 && (!finite(p[2]) || Math.abs(p[2]) <= 30);
}
function renderPoint(p){
  return [-p[1], -(finite(p[2]) ? p[2] : 0), p[0]];
}
function category(label='unknown'){
  const l = String(label).toLowerCase();
  if(/person|pedestrian/.test(l)) return 'person';
  if(/motorcycle/.test(l)) return 'motorcycle';
  if(/bicycle|cyclist/.test(l)) return 'bicycle';
  if(/bus/.test(l)) return 'bus';
  if(/truck|suv|pickup|van/.test(l)) return 'truck';
  if(/traffic.light/.test(l)) return 'traffic_light';
  if(/stop.sign/.test(l)) return 'stop_sign';
  return /car|vehicle/.test(l) ? 'car' : 'car';
}
function elevation(path, z){
  if(!Array.isArray(path)) return 0;
  const pts = path.filter(point);
  for(let i=1; i<pts.length; i++){
    const a = pts[i-1], b = pts[i];
    const az = finite(a[2]) ? a[2] : 0, bz = finite(b[2]) ? b[2] : 0;
    if(b[0] > a[0] && z >= a[0] && z <= b[0]) return -(az + (bz - az) * (z - a[0]) / (b[0] - a[0]));
  }
  return 0;
}
function roadTangentDegAt(path, z){
  if(!Array.isArray(path) || path.length < 2) return 0;
  const pts = path.filter(point);
  for(let i=1; i<pts.length; i++){
    const a = pts[i-1], b = pts[i];
    if(b[0] > a[0] && (z <= b[0] || i === pts.length - 1)){
      return Math.atan2(b[1] - a[1], b[0] - a[0]) * DEG;
    }
  }
  return 0;
}

function computeLaneTelemetry(plan){
  const lanes = Array.isArray(plan?.lanes) ? plan.lanes : [];
  const edges = Array.isArray(plan?.edges) ? plan.edges : [];
  let leftEgo = null, rightEgo = null, outerLeft = null, outerRight = null;

  for(const l of lanes){
    if(!finite(l.prob) || l.prob < 0.22 || !Array.isArray(l.pts) || l.pts.length < 2) continue;
    if(l.idx === 1) leftEgo = l;
    else if(l.idx === 2) rightEgo = l;
    else if(l.idx === 0) outerLeft = l;
    else if(l.idx === 3) outerRight = l;
  }

  let inLaneOffsetM = 0;
  let laneYawDeg = 0;
  let laneAvailable = false;

  if(leftEgo && rightEgo){
    const yL = leftEgo.pts[0][1], yR = rightEgo.pts[0][1];
    inLaneOffsetM = -(yL + yR) * 0.5;
    const p0L = leftEgo.pts[0], p2L = leftEgo.pts[Math.min(3, leftEgo.pts.length - 1)];
    const p0R = rightEgo.pts[0], p2R = rightEgo.pts[Math.min(3, rightEgo.pts.length - 1)];
    const slopeL = (p2L[1] - p0L[1]) / Math.max(1, p2L[0] - p0L[0]);
    const slopeR = (p2R[1] - p0R[1]) / Math.max(1, p2R[0] - p0R[0]);
    laneYawDeg = -Math.atan((slopeL + slopeR) * 0.5) * DEG;
    laneAvailable = true;
  } else if(leftEgo || rightEgo){
    const ref = leftEgo || rightEgo;
    const expectedHalf = leftEgo ? -1.85 : 1.85;
    inLaneOffsetM = -(ref.pts[0][1] - expectedHalf);
    const p0 = ref.pts[0], p2 = ref.pts[Math.min(3, ref.pts.length - 1)];
    laneYawDeg = -Math.atan((p2[1] - p0[1]) / Math.max(1, p2[0] - p0[0])) * DEG;
    laneAvailable = true;
  }

  let roadCenterOffsetM = inLaneOffsetM;
  if(edges.length >= 2 && edges[0]?.pts?.length && edges[1]?.pts?.length){
    const eL = edges[0].pts[0][1], eR = edges[1].pts[0][1];
    const stdL = finite(edges[0].std) ? edges[0].std : 2.0;
    const stdR = finite(edges[1].std) ? edges[1].std : 2.0;
    if(stdL < 2.2 && stdR < 2.2 && eR > eL && (eR - eL) >= 4.2 && (eR - eL) <= 24.0){
      roadCenterOffsetM = -(eL + eR) * 0.5;
    } else if(laneAvailable){
      const hasLeftAdj = outerLeft && outerLeft.prob > 0.3;
      const hasRightAdj = outerRight && outerRight.prob > 0.3;
      if(!hasLeftAdj && !hasRightAdj){
        roadCenterOffsetM = 1.7 + inLaneOffsetM;
      } else if(hasLeftAdj && !hasRightAdj){
        roadCenterOffsetM = 1.85 + inLaneOffsetM;
      } else if(!hasLeftAdj && hasRightAdj){
        roadCenterOffsetM = -1.85 + inLaneOffsetM;
      }
    }
  } else if(laneAvailable){
    roadCenterOffsetM = 1.7 + inLaneOffsetM;
  }

  return {
    laneAvailable,
    inLaneOffsetM: clamp(inLaneOffsetM, -2.2, 2.2),
    roadCenterOffsetM: clamp(roadCenterOffsetM, -8.0, 8.0),
    laneYawDeg: clamp(laneYawDeg, -20, 20)
  };
}

function normalize(state, elapsedMs=0){
  const staleState = finite(state.state_age_ms) && state.state_age_ms + elapsedMs > 1200;
  const candidate = state.plan || {};
  const staleModel = candidate.source_valid === false && (finite(candidate.source_age_ms) && candidate.source_age_ms + elapsedMs > 1500);
  const plan = staleState || staleModel ? {} : candidate;
  const perception = state.perception || {};
  const car = state.car || {};
  const egoPath = (Array.isArray(plan.path || plan.ego) ? (plan.path || plan.ego) : []).filter(point).slice(0, 64);
  const leads = Array.isArray(plan.leads) ? plan.leads : [];
  const used = new Set(), objects = [];
  const fresh = (perception.observation_age_ms ?? 0) + elapsedMs < 850 && !perception.stale && finite(perception.receive_age_ms) && perception.receive_age_ms + elapsedMs < 950;

  if(fresh && Array.isArray(perception.objects)){
    for(const o of perception.objects.slice(0, 96)){
      const modern = perception.track_lifecycle_version >= 2;
      if(modern && (!['confirmed','coasting'].includes(o.track_state) || !finite(o.observation_age_ms) || o.observation_age_ms + elapsedMs > 1300)) continue;
      const p = o.pos3d || {}, cat = category(o.label || o.category);
      if(![p.x, p.y, p.z].every(finite) || p.z <= 0 || p.z > 200 || Math.abs(p.x) > 100) continue;
      let best = -1, cost = Infinity;
      if(['car','truck','bus'].includes(cat)){
        leads.forEach((l, i) => {
          if(used.has(i) || ![l.x, l.y].every(finite) || !finite(l.prob) || l.prob < 0.35) return;
          const dx = Math.abs(l.x - p.z), dy = Math.abs(l.y - p.x), c = dx + dy * 2.5;
          if(dx < Math.min(6, Math.max(2.5, p.z * 0.12)) && dy < 1.8 && c < cost){ best = i; cost = c; }
        });
      }
      const l = leads[best];
      if(l) used.add(best);
      const objZ = l ? l.x : p.z;
      const objX = l ? l.y : p.x;
      const roadTan = roadTangentDegAt(egoPath, objZ);
      const aRel = finite(o.a_rel_mps2) ? o.a_rel_mps2 : 0;
      const vRel = clamp(finite(o.v_rel_mps) ? o.v_rel_mps : (l && finite(l.v) && finite(car.vEgo) ? l.v - car.vEgo : 0), -40, 40);
      const vLat = clamp(finite(o.v_lat_mps) ? o.v_lat_mps : 0, -15, 15);
      const isBraking = !!o.is_braking || aRel < -1.1 || (objZ < 22 && vRel < -2.5);
      const movingInward = (objX > 1.2 && vLat < -0.28) || (objX < -1.2 && vLat > 0.28);
      const ttlc = movingInward ? (Math.abs(objX) - 1.5) / Math.max(0.1, Math.abs(vLat)) : 99;
      const isCutIn = !!o.is_cut_in || (movingInward && ttlc < 2.4 && objZ < 45);

      let heading = finite(o.heading_deg) ? o.heading_deg : roadTan;
      const speedAbs = Math.hypot((car.vEgo || 0) + vRel, vLat);
      if(cat === 'car' && speedAbs < 0.8 && Math.abs(objX) > 2.6 && objZ < 28 && o.bbox2d){
        const bw = (o.bbox2d.xmax || 0) - (o.bbox2d.xmin || 0);
        const bh = (o.bbox2d.ymax || 0) - (o.bbox2d.ymin || 0);
        if(bh > 0 && (bw / bh) > 1.48) heading = objX > 0 ? -90 : 90;
      }

      objects.push({
        id: 'p' + (perception.session_id || 'legacy') + ':' + o.id,
        cat, x: objX, z: objZ,
        up: elevation(egoPath, objZ),
        confidence: clamp(finite(o.confidence) ? o.confidence : 0.8, 0, 1),
        uncertainty: Math.max(0.3, finite(o.position_uncertainty) ? o.position_uncertainty : 2.5),
        inferred: !o.calibration_valid || !finite(o.distance_confidence) || o.distance_confidence < 0.6,
        source: l ? 'fused' : 'vision',
        cutIn: isCutIn,
        braking: isBraking,
        ttc: finite(o.ttc_s) ? o.ttc_s : (vRel < -0.5 ? objZ / Math.abs(vRel) : 99),
        vz: vRel, vx: vLat,
        speedMph: Math.max(0, ((car.vEgo || 0) + vRel) * 2.236936),
        trackState: o.track_state || 'confirmed',
        observedAge: o.observation_age_ms || 0,
        headingSource: o.heading_source || 'road_prior',
        headingConfidence: o.heading_confidence || 0.8,
        heading
      });
    }
  }

  leads.slice(0, 16).forEach((l, i) => {
    if(!used.has(i) && [l.x, l.y, l.prob].every(finite) && l.x > 0 && l.x < 200 && l.prob > 0.2){
      const vRel = finite(l.v) && finite(car.vEgo) ? l.v - car.vEgo : 0;
      objects.push({
        id: 'r' + i,
        cat: category(l.label || l.category || 'car'),
        x: l.y, z: l.x,
        up: elevation(egoPath, l.x),
        confidence: l.prob,
        uncertainty: 2.0,
        inferred: false,
        source: l.radar ? 'radar' : 'model',
        cutIn: false,
        braking: vRel < -2.2 && l.x < 35,
        ttc: vRel < -0.5 ? l.x / Math.abs(vRel) : 99,
        vz: vRel, vx: 0,
        speedMph: Math.max(0, (finite(l.v) ? l.v : (car.vEgo || 0)) * 2.236936),
        heading: roadTangentDegAt(egoPath, l.x)
      });
    }
  });

  const lines = [];
  for(const lane of (Array.isArray(plan.lanes) ? plan.lanes : []).slice(0, 8)){
    const prob = lane.prob;
    if(!finite(prob) || prob < 0.18 || !Array.isArray(lane.pts)) continue;
    const pts = lane.pts.filter(point).slice(0, 128);
    if(pts.length > 1){
      lines.push({
        pts,
        confidence: clamp(prob, 0, 1),
        idx: lane.idx,
        isEgo: lane.idx === 1 || lane.idx === 2
      });
    }
  }

  const edges = [];
  for(const edge of (Array.isArray(plan.edges) ? plan.edges : []).slice(0, 4)){
    const std = finite(edge.std) ? edge.std : 2.0;
    const conf = clamp(1.0 / (1.0 + std * 0.45), 0.15, 0.95);
    if(!Array.isArray(edge.pts)) continue;
    const pts = edge.pts.filter(point).slice(0, 128);
    if(pts.length > 1) edges.push({pts, confidence: conf, std});
  }

  const structures = [];
  for(const g of (Array.isArray(plan.scene_geometry) ? plan.scene_geometry : []).slice(0, 32)){
    if(!['vision','map'].includes(g.source) || !finite(g.confidence) || g.confidence < 0.25) continue;
    const pts = Array.isArray(g.pts) ? g.pts.filter(point).slice(0, 128) : [];
    if(pts.length > 1) structures.push({...g, pts});
  }

  const laneTelemetry = computeLaneTelemetry(plan);

  return {
    objects, lines, edges, structures, path: egoPath, fresh,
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

function angleDelta(a, b){ return Math.atan2(Math.sin(b - a), Math.cos(b - a)); }
function angleDeltaDeg(a, b){ return ((b - a + 540) % 360) - 180; }
function validGeo(g){ return g && finite(g.lat) && finite(g.lon) && Math.abs(g.lat) <= 90 && Math.abs(g.lon) <= 180; }
function enu(g, origin){ return [(g.lon - origin.lon) * RAD * EARTH * Math.cos(origin.lat * RAD), (g.lat - origin.lat) * RAD * EARTH]; }
function enuToRender(point, ego, bearing){
  const a = bearing * RAD, e = point[0] - ego[0], n = point[1] - ego[1];
  return [-e * Math.cos(a) + n * Math.sin(a), e * Math.sin(a) + n * Math.cos(a)];
}

function snapToRoadNetwork(roads, px, py, preferredWayId, currentHeadingDeg, matchDirection){
  let best = null;
  for(const r of roads){
    const pts = r.points;
    if(!Array.isArray(pts) || pts.length < 2) continue;
    const isPreferred = preferredWayId && String(r.way_id) === String(preferredWayId);
    for(let i=0; i<pts.length - 1; i++){
      const ax = pts[i][0], ay = pts[i][1], bx = pts[i+1][0], by = pts[i+1][1];
      const dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
      if(len2 < 1e-6) continue;
      const t = clamp(((px - ax) * dx + (py - ay) * dy) / len2, 0, 1);
      const sx = ax + t * dx, sy = ay + t * dy;
      const dist = Math.hypot(px - sx, py - sy);

      const fwdBearing = (Math.atan2(dx, dy) * DEG + 360) % 360;
      const revBearing = (fwdBearing + 180) % 360;

      let segBearing = fwdBearing;
      if(r.oneway){
        segBearing = fwdBearing;
      } else if(isPreferred && (matchDirection === -1 || matchDirection === 1)){
        segBearing = matchDirection === -1 ? revBearing : fwdBearing;
      } else if(finite(currentHeadingDeg)){
        const errFwd = Math.abs(angleDeltaDeg(currentHeadingDeg, fwdBearing));
        const errRev = Math.abs(angleDeltaDeg(currentHeadingDeg, revBearing));
        segBearing = errRev < errFwd ? revBearing : fwdBearing;
      }

      const headErr = finite(currentHeadingDeg) ? Math.abs(angleDeltaDeg(currentHeadingDeg, segBearing)) : 0;
      const score = dist + (isPreferred ? -6.0 : 0.0) + (headErr * 0.08);
      if(!best || score < best.score){
        const rad = segBearing * RAD;
        const rightNx = Math.cos(rad);
        const rightNy = -Math.sin(rad);
        best = {
          score, dist, sx, sy, segBearing,
          rightNx, rightNy,
          road: r,
          layer: r.layer || 0
        };
      }
    }
  }
  return best;
}

class MapAnchor {
  constructor(){
    this.geometry = null;
    this.pose = null;
    this.lastMono = -Infinity;
    this.heading = null;
    this.drOffset = null;
    this.lastFrameTime = null;
    this.vEgo = 0;
    this.steerDeg = 0;
    this.laneTelemetry = {laneAvailable: false, inLaneOffsetM: 0, roadCenterOffsetM: 0, laneYawDeg: 0};
    this.reason = 'waiting for GPS / map';
  }

  updateVehicleState(car, laneTelemetry){
    if(car){
      this.vEgo = finite(car.vEgo) ? car.vEgo : 0;
      this.steerDeg = finite(car.steer) ? car.steer : 0;
    }
    if(laneTelemetry) this.laneTelemetry = laneTelemetry;
  }

  geometryUpdate(p, now){
    if(!p || p.available !== true){
      if(!this.geometry){ this.reason = p?.reason || 'map unavailable'; return false; }
      return true;
    }
    if(p.coordinate_system !== 'enu_m' || !validGeo(p.origin) || !Array.isArray(p.roads) || !p.geometry_id){
      this.reason = 'invalid map geometry';
      return false;
    }
    if(this.geometry && this.geometry.geometry_id !== p.geometry_id && validGeo(this.geometry.origin)){
      if(this.drOffset){
        const shift = enu(this.geometry.origin, p.origin);
        this.drOffset[0] += shift[0];
        this.drOffset[1] += shift[1];
      }
    }
    this.geometry = p;
    if(validGeo(p.gps)) this.poseUpdate(p, now);
    return true;
  }

  poseUpdate(p, now){
    if(!p || !this.geometry || !validGeo(p.gps)) return false;
    const rawEnu = enu(p.gps, this.geometry.origin);
    const isNewFix = finite(p.source_mono) && p.source_mono > this.lastMono;

    if(this.drOffset === null){
      this.drOffset = [rawEnu[0], rawEnu[1]];
    } else if(isNewFix && (p.source_age_s ?? 0) < 3.0){
      const err = Math.hypot(rawEnu[0] - this.drOffset[0], rawEnu[1] - this.drOffset[1]);
      const gain = (this.vEgo > 0.3 || err > 18.0) ? 0.35 : 0.0;
      this.drOffset[0] += (rawEnu[0] - this.drOffset[0]) * gain;
      this.drOffset[1] += (rawEnu[1] - this.drOffset[1]) * gain;
    }

    if(finite(p.gps.bearing_deg) && p.gps.speed_mps > 2.2){
      if(this.heading === null) this.heading = p.gps.bearing_deg;
      else this.heading = (this.heading + angleDeltaDeg(this.heading, p.gps.bearing_deg) * 0.35 + 360) % 360;
    } else if(this.heading === null && finite(p.gps.bearing_deg)){
      this.heading = p.gps.bearing_deg;
    }

    if(isNewFix) this.lastMono = p.source_mono;
    this.pose = {...p, received: now};
    return true;
  }

  frame(now){
    if(!this.geometry || !Array.isArray(this.geometry.roads) || !this.geometry.roads.length){
      return {valid: false, reason: this.reason};
    }
    const dt = this.lastFrameTime ? clamp((now - this.lastFrameTime) / 1000, 0, 0.2) : 0.033;
    this.lastFrameTime = now;

    if(this.drOffset === null){
      this.drOffset = [0, 0];
    }

    if(this.vEgo > 0.05 && this.heading !== null){
      const wheelRad = (this.steerDeg / STEER_RATIO) * RAD;
      const yawRateRad = -(this.vEgo / WHEELBASE_M) * Math.tan(wheelRad);
      this.heading = (this.heading + (yawRateRad * DEG) * dt + 360) % 360;
      const hRad = this.heading * RAD;
      this.drOffset[0] += this.vEgo * dt * Math.sin(hRad);
      this.drOffset[1] += this.vEgo * dt * Math.cos(hRad);
    }

    const snap = snapToRoadNetwork(
      this.geometry.roads,
      this.drOffset[0],
      this.drOffset[1],
      this.pose?.matched_way_id,
      this.heading,
      this.pose?.match_direction
    );

    let finalOffset = [this.drOffset[0], this.drOffset[1]];
    let finalBearing = this.heading ?? 0;
    let layer = 0;
    let statusText = 'Dead-reckoning · Map active';

    if(snap && snap.dist < 28.0){
      layer = snap.layer;
      this.drOffset[0] += (snap.sx - this.drOffset[0]) * clamp(dt * 2.5, 0, 0.25);
      this.drOffset[1] += (snap.sy - this.drOffset[1]) * clamp(dt * 2.5, 0, 0.25);

      const targetHeading = (snap.segBearing + (this.laneTelemetry.laneAvailable ? this.laneTelemetry.laneYawDeg : 0) + 360) % 360;
      this.heading = targetHeading;
      finalBearing = targetHeading;

      const latOffsetM = this.laneTelemetry.laneAvailable ? this.laneTelemetry.roadCenterOffsetM : 1.65;
      finalOffset = [
        snap.sx + snap.rightNx * latOffsetM,
        snap.sy + snap.rightNy * latOffsetM
      ];
      const roadLabel = snap.road.name || snap.road.highway || 'Road';
      statusText = `Snapped · ${roadLabel}` + (this.laneTelemetry.laneAvailable ? ' · Lane-Locked' : '');
    }

    return {
      valid: true,
      offset: finalOffset,
      bearing: finalBearing,
      layer,
      geometry: this.geometry,
      reason: statusText
    };
  }
}

const api = {normalize, renderPoint, category, point, elevation, angleDelta, MapAnchor, enu, enuToRender};
root.SceneCore = api;
if(typeof module !== 'undefined') module.exports = api;
})(typeof globalThis !== 'undefined' ? globalThis : this);
