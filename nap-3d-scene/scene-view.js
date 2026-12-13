/* NAP Tesla FSD v13 3D Scene Renderer: Ribbon Lanes, Lane-Locked Map, Parking Lots & HUD Pills */
'use strict';
const $ = id => document.getElementById(id), scene = new THREE.Scene();
const perspectiveCamera = new THREE.PerspectiveCamera(42, 1, 0.1, 320);
const birdCamera = new THREE.OrthographicCamera(-35.2, 35.2, 22, -22, 0.1, 500);
let camera = perspectiveCamera;

const renderer = new THREE.WebGLRenderer({antialias: true, powerPreference: 'high-performance'});
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
renderer.outputEncoding = THREE.sRGBEncoding;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
$('view').appendChild(renderer.domElement);

const labelsContainer = document.createElement('div');
labelsContainer.style.cssText = 'position:fixed;inset:0;pointer-events:none;z-index:5;overflow:hidden;';
$('view').appendChild(labelsContainer);

const controls = new THREE.OrbitControls(camera, renderer.domElement);
controls.enableDamping = true; controls.dampingFactor = 0.12; controls.screenSpacePanning = true;
controls.minZoom = 0.4; controls.maxZoom = 4; controls.minDistance = 4; controls.maxDistance = 140;
controls.maxPolarAngle = Math.PI * 0.485;
controls.panSpeed = 0.8; controls.rotateSpeed = 0.65; controls.zoomSpeed = 0.7;
controls.touches.ONE = THREE.TOUCH.ROTATE; controls.touches.TWO = THREE.TOUCH.DOLLY_PAN;

const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.75); scene.add(hemi);
const sun = new THREE.DirectionalLight(0xffffff, 1.05); sun.position.set(-18, 32, -16); scene.add(sun);
const fill = new THREE.DirectionalLight(0x38bdf8, 0.32); fill.position.set(20, 12, 25); scene.add(fill);

const paint = new THREE.MeshPhongMaterial({color: 0x3b4654, specular: 0x94a3b8, shininess: 75});
const cutInPaint = new THREE.MeshPhongMaterial({color: 0xd97706, emissive: 0x451a03, specular: 0xfde68a, shininess: 80});
const darkPaint = new THREE.MeshPhongMaterial({color: 0x252f3d, specular: 0x64748b, shininess: 60});
const glass = new THREE.MeshPhongMaterial({color: 0x0f172a, specular: 0x93c5fd, shininess: 95});
const rubber = new THREE.MeshLambertMaterial({color: 0x111827});
const metal = new THREE.MeshPhongMaterial({color: 0x94a3b8, specular: 0xffffff, shininess: 85});
const pedestrianMat = new THREE.MeshPhongMaterial({color: 0xcbd5e1, emissive: 0x1e293b, shininess: 40});
const whiteLamp = new THREE.MeshBasicMaterial({color: 0xf0f9ff});
const rearLampIdle = new THREE.MeshBasicMaterial({color: 0x550a12});
const rearLampBrake = new THREE.MeshBasicMaterial({color: 0xff0033});
const blinkerLamp = new THREE.MeshBasicMaterial({color: 0xf59e0b});
const neutralMat = new THREE.MeshLambertMaterial({color: 0x64748b});

const boxGeo = new THREE.BoxGeometry(1, 1, 1), sphereGeo = new THREE.SphereGeometry(1, 16, 10);
const wheelGeo = new THREE.CylinderGeometry(0.33, 0.33, 0.22, 16); wheelGeo.rotateZ(Math.PI / 2);
const rimGeo = new THREE.CylinderGeometry(0.23, 0.23, 0.23, 12); rimGeo.rotateZ(Math.PI / 2);

function mesh(g, geo, mat, x=0, y=0, z=0){ const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); g.add(m); return m; }
function box(g, w, h, l, x, y, z, mat=paint){ const m = mesh(g, boxGeo, mat, x, y, z); m.scale.set(w, h, l); return m; }
function ellipsoid(g, x, y, z, w, h, l, mat=paint){ const m = mesh(g, sphereGeo, mat, x, y, z); m.scale.set(w, h, l); return m; }

function roundedGeometry(w, h, l, r=0.12){
  const s = new THREE.Shape(), x = -w/2, y = -h/2;
  s.moveTo(x+r, y); s.lineTo(x+w-r, y); s.quadraticCurveTo(x+w, y, x+w, y+r);
  s.lineTo(x+w, y+h-r); s.quadraticCurveTo(x+w, y+h, x+w-r, y+h);
  s.lineTo(x+r, y+h); s.quadraticCurveTo(x, y+h, x, y+h-r);
  s.lineTo(x, y+r); s.quadraticCurveTo(x, y, x+r, y);
  const geo = new THREE.ExtrudeGeometry(s, {depth: l, steps: 1, bevelEnabled: true, bevelSegments: 2, bevelSize: 0.035, bevelThickness: 0.035, curveSegments: 4});
  geo.translate(0, 0, -l/2); geo.computeVertexNormals(); return geo;
}
function wheel(g, x, z){ mesh(g, wheelGeo, rubber, x, 0.34, z); mesh(g, rimGeo, metal, x, 0.34, z); }
function sedanCabin(){
  const s = new THREE.Shape(); s.moveTo(-1.05, 1.02); s.lineTo(-0.35, 1.61); s.lineTo(0.75, 1.61); s.lineTo(1.3, 1.02); s.closePath();
  const g = new THREE.ExtrudeGeometry(s, {depth: 1.42, bevelEnabled: true, bevelSize: 0.035, bevelThickness: 0.035, bevelSegments: 2, steps: 1});
  g.rotateY(Math.PI / 2); g.translate(-0.71, 0, 0); return g;
}
function sedanHull(){
  const sections = [[-2.25, 0.65, 0.65], [-1.95, 0.88, 0.91], [-0.9, 0.94, 1.02], [0.8, 0.94, 1.02], [1.8, 0.82, 0.85], [2.25, 0.57, 0.62]], p = [], idx = [];
  sections.forEach(([z, w, h]) => { [[w*0.84, 0.4], [w, 0.55], [w, h-0.15], [w*0.8, h], [-w*0.8, h], [-w, h-0.15], [-w, 0.55], [-w*0.84, 0.4]].forEach(([x, y]) => p.push(x, y, z)); });
  for(let i=0; i<sections.length-1; i++) for(let k=0; k<8; k++){ const a = i*8+k, b = i*8+(k+1)%8, c = b+8, d = a+8; idx.push(a, b, c, a, c, d); }
  for(let k=1; k<7; k++){ idx.push(0, k+1, k); const a = (sections.length-1)*8; idx.push(a, a+k, a+k+1); }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(p, 3)); g.setIndex(idx); g.computeVertexNormals(); return g;
}
function limb(g, a, b, r, mat=pedestrianMat){
  const va = new THREE.Vector3(...a), vb = new THREE.Vector3(...b), d = vb.clone().sub(va);
  const m = mesh(g, new THREE.CylinderGeometry(r, r*0.9, d.length(), 10), mat);
  m.position.copy(va.add(vb).multiplyScalar(0.5));
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize());
  return m;
}
function person(g, cycling=false){
  ellipsoid(g, 0, 1.54, 0, 0.14, 0.17, 0.14, pedestrianMat);
  ellipsoid(g, 0, 1.08, cycling ? 0.14 : 0, 0.22, 0.34, 0.14, pedestrianMat);
  const legL = limb(g, [-0.11, 0.85, 0], [-0.12, 0.12, cycling ? 0.22 : 0.04], 0.08);
  const legR = limb(g, [0.11, 0.85, 0], [0.12, 0.12, cycling ? -0.22 : -0.04], 0.08);
  const armL = limb(g, [-0.23, 1.28, 0], [-0.26, 0.76, cycling ? 0.35 : -0.04], 0.06);
  const armR = limb(g, [0.23, 1.28, 0], [0.26, 0.76, cycling ? 0.35 : 0.04], 0.06);
  g.userData.limbs = {legL, legR, armL, armR};
}

function buildVehicleModel(cat){
  const g = new THREE.Group();
  const brakeMeshes = [];
  const bodyMeshes = [];
  if(cat === 'car'){
    bodyMeshes.push(mesh(g, sedanHull(), paint));
    mesh(g, sedanCabin(), glass);
    bodyMeshes.push(mesh(g, roundedGeometry(1.22, 0.035, 1.03, 0.04), paint, 0, 1.63, -0.2));
    bodyMeshes.push(box(g, 1.3, 0.045, 0.32, 0, 1.02, 1.5, paint));
    brakeMeshes.push(box(g, 1.52, 0.055, 0.06, 0, 0.82, -2.21, rearLampIdle));
    for(const x of [-1, 1]){
      wheel(g, x*0.93, -1.4); wheel(g, x*0.93, 1.4);
      box(g, 0.38, 0.07, 0.07, x*0.58, 0.72, 2.18, whiteLamp);
      brakeMeshes.push(box(g, 0.48, 0.08, 0.06, x*0.55, 0.79, -2.19, rearLampIdle));
      bodyMeshes.push(ellipsoid(g, x*1.01, 1.14, 0.55, 0.13, 0.07, 0.16, paint));
    }
  } else if(cat === 'truck' || cat === 'bus'){
    const bus = cat === 'bus', length = bus ? 10 : 6.2;
    bodyMeshes.push(mesh(g, roundedGeometry(2.35, bus ? 2.7 : 2.1, bus ? 9.8 : 4.2, 0.14), paint, 0, 1.55, bus ? 0 : -0.9));
    if(bus){
      box(g, 2.48, 0.85, 8.4, 0, 2.1, 0, glass);
    } else {
      bodyMeshes.push(mesh(g, roundedGeometry(2.25, 1.75, 2.1, 0.2), darkPaint, 0, 1.25, 1.8));
      box(g, 2.0, 0.65, 0.08, 0, 1.72, 2.86, glass);
    }
    brakeMeshes.push(box(g, 2.1, 0.09, 0.07, 0, 0.78, -length/2 - 0.02, rearLampIdle));
    for(const x of [-1, 1]){
      wheel(g, x*1.12, -length*0.32); wheel(g, x*1.12, length*0.32);
      box(g, 0.35, 0.08, 0.06, x*0.82, 0.72, length/2 - 0.03, whiteLamp);
      brakeMeshes.push(box(g, 0.38, 0.1, 0.06, x*0.85, 0.75, -length/2 + 0.02, rearLampIdle));
    }
  } else if(cat === 'person'){
    person(g);
  } else if(cat === 'bicycle' || cat === 'motorcycle'){
    const moto = cat === 'motorcycle';
    for(const z of [-0.7, 0.7]){
      const geo = new THREE.TorusGeometry(0.34, moto ? 0.085 : 0.045, 8, 16);
      geo.rotateY(Math.PI / 2); mesh(g, geo, rubber, 0, 0.35, z);
    }
    limb(g, [0, 0.36, -0.7], [0, 0.8, 0], 0.045, metal);
    limb(g, [0, 0.36, 0.7], [0, 0.8, 0.4], 0.045, metal);
    box(g, 0.55, 0.06, 0.08, 0, 1.04, 0.65, metal);
    if(moto) ellipsoid(g, 0, 0.75, 0.1, 0.23, 0.2, 0.5, darkPaint);
    person(g, true);
    brakeMeshes.push(box(g, 0.16, 0.08, 0.06, 0, 0.78, -0.85, rearLampIdle));
  } else {
    bodyMeshes.push(mesh(g, roundedGeometry(1.55, 0.8, 2.3, 0.2), neutralMat, 0, 0.55, 0));
  }
  g.userData.brakeMeshes = brakeMeshes;
  g.userData.bodyMeshes = bodyMeshes;
  return g;
}

const ego = new THREE.Group(); scene.add(ego);
const fallbackEgo = buildVehicleModel('car');
ego.add(fallbackEgo);
let modelLoaded = false;

new THREE.GLTFLoader().load('/vendor/model-s/model-s-isteven-v1.glb', gltf => {
  const m = gltf.scene; m.updateMatrixWorld(true);
  let bounds = new THREE.Box3().setFromObject(m), size = bounds.getSize(new THREE.Vector3());
  if(size.x > size.z) m.rotation.y += Math.PI / 2;
  m.updateMatrixWorld(true);
  let grille = null; m.traverse(o => { if(o.isMesh && /grill/i.test(o.name)) grille = o; });
  if(grille && new THREE.Box3().setFromObject(grille).getCenter(new THREE.Vector3()).z < 0) m.rotation.y += Math.PI;
  m.updateMatrixWorld(true); bounds = new THREE.Box3().setFromObject(m); size = bounds.getSize(new THREE.Vector3());
  const center = bounds.getCenter(new THREE.Vector3()), scale = 4.97 / size.z;
  m.scale.multiplyScalar(scale);
  m.position.add(new THREE.Vector3(-center.x * scale, -bounds.min.y * scale, -center.z * scale));
  m.traverse(o => {
    if(!o.isMesh) return;
    const old = o.material, painted = /bod/i.test(o.name);
    o.material = painted ? new THREE.MeshPhongMaterial({color: 0xdce6f2, specular: 0xffffff, shininess: 90}) :
                           new THREE.MeshLambertMaterial({color: old.color, map: old.map || null, transparent: !!old.transparent, opacity: old.opacity});
    o.material.depthWrite = !o.material.transparent;
  });
  ego.clear(); ego.add(m);
  ego.userData.brakeBar = box(ego, 1.48, 0.055, 0.06, 0, 0.84, -2.42, rearLampIdle);
  ego.userData.leftTurn = box(ego, 0.18, 0.06, 0.06, 0.72, 0.80, -2.42, rearLampIdle);
  ego.userData.rightTurn = box(ego, 0.18, 0.06, 0.06, -0.72, 0.80, -2.42, rearLampIdle);
  modelLoaded = true;
}, undefined, () => {});

const groundMat = new THREE.MeshBasicMaterial({color: 0x080b11, toneMapped: false});
const ground = mesh(scene, new THREE.PlaneGeometry(700, 700), groundMat, 0, -0.05, 100);
ground.rotation.x = -Math.PI / 2;

const shadowCanvas = document.createElement('canvas'); shadowCanvas.width = 128; shadowCanvas.height = 128;
const sctx = shadowCanvas.getContext('2d'), grad = sctx.createRadialGradient(64, 64, 10, 64, 64, 62);
grad.addColorStop(0, 'rgba(0,0,0,0.65)'); grad.addColorStop(1, 'rgba(0,0,0,0)');
sctx.fillStyle = grad; sctx.fillRect(0, 0, 128, 128);
const shadowGeo = new THREE.PlaneGeometry(1, 1); shadowGeo.rotateX(-Math.PI / 2);
const shadowMat = new THREE.MeshBasicMaterial({map: new THREE.CanvasTexture(shadowCanvas), transparent: true, depthWrite: false, opacity: 0.8});
const egoShadow = mesh(scene, shadowGeo, shadowMat, 0, 0.005, 0); egoShadow.scale.set(3.4, 1, 6.4);

const roadSurfaceGroup = new THREE.Group(); scene.add(roadSurfaceGroup);
const ribbonGroup = new THREE.Group(); scene.add(ribbonGroup);

function buildRibbonGeometry(pts, widthM, yOffset=0.025){
  const v = [], uvs = [], indices = [];
  const valid = pts.slice(0, 128);
  if(valid.length < 2) return null;
  let distAcc = 0;
  for(let i=0; i<valid.length; i++){
    const p = SceneCore.renderPoint(valid[i]);
    const prev = SceneCore.renderPoint(valid[Math.max(0, i-1)]);
    const next = SceneCore.renderPoint(valid[Math.min(valid.length-1, i+1)]);
    if(i > 0){
      const prevActual = SceneCore.renderPoint(valid[i-1]);
      distAcc += Math.hypot(p[0] - prevActual[0], p[2] - prevActual[2]);
    }
    const dx = next[0] - prev[0], dz = next[2] - prev[2], len = Math.hypot(dx, dz) || 1;
    const nx = (dz / len) * (widthM * 0.5), nz = -(dx / len) * (widthM * 0.5);
    v.push(p[0] - nx, p[1] + yOffset, p[2] - nz, p[0] + nx, p[1] + yOffset, p[2] + nz);
    uvs.push(0, distAcc, 1, distAcc);
    if(i > 0){
      const k = (i - 1) * 2;
      indices.push(k, k+1, k+2, k+1, k+3, k+2);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  return geo;
}

function buildDrivableCorridor(edges, path){
  roadSurfaceGroup.children.slice().forEach(o => { roadSurfaceGroup.remove(o); o.geometry?.dispose(); o.material?.dispose(); });
  let leftPts = null, rightPts = null;
  if(edges.length >= 2 && edges[0].pts.length >= 4 && edges[1].pts.length >= 4){
    leftPts = edges[0].pts; rightPts = edges[1].pts;
  } else if(path.length >= 4){
    leftPts = path.map(p => [p[0], p[1] - 3.6, p[2] || 0]);
    rightPts = path.map(p => [p[0], p[1] + 3.6, p[2] || 0]);
  }
  if(!leftPts || !rightPts) return;
  const count = Math.min(leftPts.length, rightPts.length, 64);
  const v = [], indices = [];
  for(let i=0; i<count; i++){
    const pl = SceneCore.renderPoint(leftPts[i]);
    const pr = SceneCore.renderPoint(rightPts[i]);
    v.push(pl[0], pl[1] + 0.008, pl[2], pr[0], pr[1] + 0.008, pr[2]);
    if(i > 0){
      const k = (i - 1) * 2;
      indices.push(k, k+1, k+2, k+1, k+3, k+2);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  geo.setIndex(indices);
  const mat = new THREE.MeshBasicMaterial({
    color: night ? 0x131c27 : 0xcbd5e1,
    transparent: true, opacity: night ? 0.82 : 0.55,
    side: THREE.DoubleSide, depthWrite: false
  });
  roadSurfaceGroup.add(new THREE.Mesh(geo, mat));
}

function renderSceneRibbons(data, now){
  ribbonGroup.children.slice().forEach(o => { ribbonGroup.remove(o); o.geometry?.dispose(); o.material?.dispose(); });
  buildDrivableCorridor(data.edges || [], data.path || []);

  if(layers.path && data.path && data.path.length > 1){
    const isLaneChange = data.car?.leftBlinker || data.car?.rightBlinker;
    const pathGeo = buildRibbonGeometry(data.path, 2.85, 0.022);
    if(pathGeo){
      const pathColor = isLaneChange ? new THREE.Color(0xa855f7) : (data.driveActive ? new THREE.Color(0x00f0ff) : new THREE.Color(0x38bdf8));
      const pathShader = new THREE.ShaderMaterial({
        transparent: true, depthWrite: false, side: THREE.DoubleSide,
        uniforms: {
          uColor: {value: pathColor},
          uTime: {value: now * 0.003}
        },
        vertexShader: `
          varying vec2 vUv;
          void main(){ vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
        `,
        fragmentShader: `
          uniform vec3 uColor;
          uniform float uTime;
          varying vec2 vUv;
          void main(){
            float edge = smoothstep(0.0, 0.18, vUv.x) * smoothstep(1.0, 0.82, vUv.x);
            float distFade = clamp(1.0 - vUv.y / 95.0, 0.0, 1.0);
            float pulse = 0.78 + 0.22 * sin(vUv.y * 0.55 - uTime * 3.5);
            float centerLine = smoothstep(0.47, 0.5, vUv.x) * smoothstep(0.53, 0.5, vUv.x) * 0.35;
            gl_FragColor = vec4(uColor, (edge * 0.42 * pulse + centerLine) * distFade);
          }
        `
      });
      ribbonGroup.add(new THREE.Mesh(pathGeo, pathShader));
    }
  }

  if(layers.lanes){
    for(const l of (data.lines || [])){
      const width = l.isEgo ? 0.18 : 0.12;
      const geo = buildRibbonGeometry(l.pts, width, 0.03);
      if(!geo) continue;
      const color = l.isEgo ? (night ? 0xf8fafc : 0x1e293b) : (night ? 0x64748b : 0x64748b);
      const mat = new THREE.MeshBasicMaterial({
        color, transparent: true,
        opacity: l.isEgo ? Math.max(0.55, l.confidence) : Math.max(0.28, l.confidence * 0.65),
        side: THREE.DoubleSide, depthWrite: false
      });
      ribbonGroup.add(new THREE.Mesh(geo, mat));
    }
    for(const e of (data.edges || [])){
      const geo = buildRibbonGeometry(e.pts, 0.22, 0.032);
      if(!geo) continue;
      const mat = new THREE.MeshBasicMaterial({
        color: night ? 0x475569 : 0x94a3b8,
        transparent: true, opacity: Math.max(0.3, e.confidence * 0.65),
        side: THREE.DoubleSide, depthWrite: false
      });
      ribbonGroup.add(new THREE.Mesh(geo, mat));
    }
  }
}

const ringGeo = new THREE.RingGeometry(0.95, 1.02, 40); ringGeo.rotateX(-Math.PI / 2);
const nodes = new Map();
let selected = null;

function nodeFor(o){
  if(nodes.has(o.id)) return nodes.get(o.id);
  const n = new THREE.Group();
  const vehicleMesh = buildVehicleModel(o.cat);
  n.add(vehicleMesh);
  const ring = mesh(n, ringGeo, new THREE.MeshBasicMaterial({color: 0x38bdf8, transparent: true, opacity: 0.55, depthWrite: false, side: THREE.DoubleSide}), 0, 0.025, 0);
  const sh = mesh(n, shadowGeo, shadowMat, 0, 0.005, 0);
  sh.scale.set(o.cat === 'person' ? 1.2 : 2.7, 1, o.cat === 'truck' || o.cat === 'bus' ? 9.5 : o.cat === 'person' ? 1.2 : 5.3);

  const labelEl = document.createElement('div');
  labelEl.style.cssText = 'position:absolute;transform:translate(-50%,-100%);padding:3px 8px;border-radius:999px;background:rgba(15,23,42,0.82);backdrop-filter:blur(8px);border:1px solid rgba(148,163,184,0.35);color:#f8fafc;font:650 11px system-ui,-apple-system,sans-serif;white-space:nowrap;box-shadow:0 4px 12px rgba(0,0,0,0.45);';
  labelsContainer.appendChild(labelEl);

  n.userData = {id: o.id, cat: o.cat, data: o, vehicleMesh, ring, labelEl, initialized: false};
  scene.add(n);
  nodes.set(o.id, n);
  return n;
}

let state = {}, received = 0, source = 'live', frames = null, frame = 0, paused = false, lastReplay = 0, lastRender = 0, packetKey = '', latest = {objects: [], lines: [], edges: [], structures: [], path: [], fresh: false}, cameraMode = 'follow', night = true;
const layers = {lanes: true, path: true, evidence: true, uncertainty: false, radar: true};
for(const name of Object.keys(layers)) $('layer-' + name).onchange = e => { layers[name] = e.target.checked; packetKey = ''; };

function setTheme(dark){
  night = dark;
  document.body.classList.toggle('night', dark);
  scene.background = new THREE.Color(dark ? 0x080a0e : 0xedf0f2);
  scene.fog = new THREE.FogExp2(dark ? 0x080a0e : 0xedf0f2, 0.0065);
  groundMat.color.setHex(dark ? 0x080a0e : 0xe2e8f0).convertSRGBToLinear();
  scene.fog.color.convertSRGBToLinear();
  hemi.intensity = dark ? 0.65 : 0.75;
  sun.intensity = dark ? 0.85 : 1.0;
  packetKey = '';
  try{ localStorage.setItem('nap-spatial-theme', dark ? 'night' : 'day'); }catch(e){}
}
setTheme(localStorage.getItem('nap-spatial-theme') !== 'day');
$('theme').onclick = () => setTheme(!night);

function setCamera(mode, reset=false){
  cameraMode = mode;
  camera = mode === 'top' ? birdCamera : perspectiveCamera;
  controls.object = camera;
  controls.enabled = mode !== 'follow';
  controls.enableRotate = mode === 'free';
  controls.screenSpacePanning = mode !== 'top';
  controls.mouseButtons.LEFT = mode === 'top' ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE;
  controls.touches.ONE = mode === 'top' ? THREE.TOUCH.PAN : THREE.TOUCH.ROTATE;
  document.querySelectorAll('[data-camera]').forEach(b => b.classList.toggle('active', b.dataset.camera === mode));
  $('hint').hidden = mode === 'follow';
  if(mode === 'free'){
    controls.target.set(0, 1, 16); camera.position.set(0, 8.5, -13.5);
  } else if(mode === 'follow'){
    camera.position.set(0, 7.2, -11.5); controls.target.set(0, 0.8, 24);
  } else {
    camera.zoom = 1; camera.updateProjectionMatrix(); camera.position.set(0, 62, -20); controls.target.set(0, 0, 20);
  }
  camera.lookAt(controls.target); controls.update();
}
setCamera('follow');
document.querySelectorAll('[data-camera]').forEach(b => b.onclick = () => setCamera(b.dataset.camera, true));
$('center').onclick = () => { selected = null; $('selection').style.display = 'none'; setCamera(cameraMode, true); };
$('fullscreen').onclick = () => { if(document.fullscreenElement) document.exitFullscreen(); else document.documentElement.requestFullscreen?.(); };

function resize(){
  renderer.setSize(innerWidth, innerHeight);
  perspectiveCamera.aspect = innerWidth / innerHeight;
  perspectiveCamera.fov = innerWidth < 650 ? 50 : 42;
  perspectiveCamera.updateProjectionMatrix();
  birdCamera.left = -22 * innerWidth / innerHeight; birdCamera.right = 22 * innerWidth / innerHeight;
  birdCamera.top = 22; birdCamera.bottom = -22; birdCamera.updateProjectionMatrix();
}
addEventListener('resize', resize); resize();

let sse = null;
function connectStream(){
  if(sse || typeof EventSource === 'undefined') return;
  sse = new EventSource('/api/state/stream');
  sse.onmessage = e => {
    if(source === 'live'){
      try{ state = JSON.parse(e.data); received = performance.now(); }catch(err){}
    }
  };
  sse.onerror = () => { sse.close(); sse = null; setTimeout(connectStream, 1000); };
}
connectStream();
async function poll(){
  if(source === 'live' && !document.hidden && !sse){
    try{
      const r = await fetch('/api/state?view=world3d', {cache: 'no-store'});
      if(r.ok){ state = await r.json(); received = performance.now(); }
    }catch(e){}
  }
  setTimeout(poll, 250);
}
poll();

function applySnapshot(data, now){
  const alive = new Set();
  for(const o of data.objects.slice(0, 48)){
    if(o.source !== 'vision' && o.source !== 'fused' && !layers.radar) continue;
    alive.add(o.id);
    const n = nodeFor(o);
    if(n.userData.cat !== o.cat){
      scene.remove(n); n.userData.labelEl.remove(); nodes.delete(o.id);
      nodeFor(o);
    } else {
      n.userData.data = o;
    }
  }
  for(const [id, n] of nodes){
    if(!alive.has(id)){
      scene.remove(n); n.userData.labelEl.remove(); nodes.delete(id);
      if(selected === id){ selected = null; $('selection').style.display = 'none'; }
    }
  }
  renderSceneRibbons(data, now);
}

const mapAnchor = new SceneCore.MapAnchor(), mapRoot = new THREE.Group();
scene.add(mapRoot); mapRoot.scale.x = -1; mapRoot.visible = false;
const mapRoadMaterial = new THREE.MeshBasicMaterial({color: 0x1e293b, toneMapped: false, side: THREE.DoubleSide, depthWrite: true});
const mapParkingMaterial = new THREE.MeshBasicMaterial({color: 0x172030, toneMapped: false, side: THREE.DoubleSide, depthWrite: true});
const mapLineMaterial = new THREE.LineDashedMaterial({color: 0x475569, transparent: true, opacity: 0.65, dashSize: 2.2, gapSize: 2.0});

let mapMode = localStorage.getItem('nap-spatial-map-mode') || 'auto', builtMap = '', mapAttribution = '';
if(!['auto','map','scene'].includes(mapMode)) mapMode = 'auto';
function mapModeLabel(){
  const labels = {auto: 'Auto map', map: 'Mapped', scene: 'Scene'};
  $('map-mode').textContent = labels[mapMode];
  $('map-mode').classList.toggle('active', mapMode !== 'scene');
}
mapModeLabel();
$('map-mode').onclick = () => {
  mapMode = mapMode === 'auto' ? 'map' : mapMode === 'map' ? 'scene' : 'auto';
  localStorage.setItem('nap-spatial-map-mode', mapMode);
  mapModeLabel();
};

function buildMap(payload, layer){
  const id = payload.geometry_id + ':' + layer + ':' + (night ? 'n' : 'd');
  if(builtMap === id) return;
  mapRoot.children.slice().forEach(o => { mapRoot.remove(o); o.geometry?.dispose(); if(o.userData.ownedMaterial) o.material.dispose(); });
  mapRoadMaterial.color.setHex(night ? 0x1a2432 : 0xcbd5e1).convertSRGBToLinear();
  mapParkingMaterial.color.setHex(night ? 0x151e2b : 0xd8e0e8).convertSRGBToLinear();

  const v = [], indices = [], pv = [], pIndices = [], center = [];
  for(const r of payload.roads.slice(0, 140)){
    if((r.layer || 0) !== layer) continue;
    const pts = (r.points || []).filter(p => Array.isArray(p) && p.length >= 2 && p.every(Number.isFinite) && Math.abs(p[0]) < 600 && Math.abs(p[1]) < 600).slice(0, 256);
    if(pts.length < 2) continue;
    const isPark = !!r.is_parking;
    const width = Number.isFinite(r.width_m) ? Math.max(3.2, Math.min(34, r.width_m)) : 5.8;
    const targetV = isPark ? pv : v;
    const targetIdx = isPark ? pIndices : indices;
    const start = targetV.length / 3;
    pts.forEach((p, i) => {
      const a = pts[Math.max(0, i-1)], b = pts[Math.min(pts.length-1, i+1)], dx = b[0] - a[0], dz = b[1] - a[1], len = Math.hypot(dx, dz) || 1;
      const nx = (dz / len) * (width / 2), nz = -(dx / len) * (width / 2);
      targetV.push(p[0] - nx, -0.018, p[1] - nz, p[0] + nx, -0.018, p[1] + nz);
      if(i){
        const k = start + (i - 1) * 2;
        targetIdx.push(k, k+1, k+2, k+1, k+3, k+2);
      }
      if(isPark && i > 0){
        const segLen = Math.hypot(p[0] - pts[i-1][0], p[1] - pts[i-1][1]);
        const steps = Math.floor(segLen / 2.8);
        for(let s=1; s<=steps; s++){
          const f = s / (steps + 1);
          const sx = pts[i-1][0] + (p[0] - pts[i-1][0]) * f;
          const sz = pts[i-1][1] + (p[1] - pts[i-1][1]) * f;
          center.push(sx + nx * 0.9, 0.002, sz + nz * 0.9, sx + nx * 2.4, 0.002, sz + nz * 2.4);
          center.push(sx - nx * 0.9, 0.002, sz - nz * 0.9, sx - nx * 2.4, 0.002, sz - nz * 2.4);
        }
      }
    });
    if(!isPark){
      for(let i=1; i<pts.length; i++) center.push(pts[i-1][0], 0.004, pts[i-1][1], pts[i][0], 0.004, pts[i][1]);
    }
  }
  if(v.length){
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3)); g.setIndex(indices);
    const m = new THREE.Mesh(g, mapRoadMaterial); m.frustumCulled = false; mapRoot.add(m);
  }
  if(pv.length){
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pv, 3)); g.setIndex(pIndices);
    const m = new THREE.Mesh(g, mapParkingMaterial); m.frustumCulled = false; mapRoot.add(m);
  }
  if(center.length){
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(center, 3));
    const l = new THREE.LineSegments(g, mapLineMaterial); l.computeLineDistances(); l.frustumCulled = false; mapRoot.add(l);
  }
  for(const j of (payload.junctions || []).slice(0, 48)){
    if((j.layer || 0) !== layer || !Array.isArray(j.xy)) continue;
    const m = new THREE.Mesh(new THREE.CylinderGeometry(3.4, 3.4, 0.015, 20), mapRoadMaterial);
    m.position.set(j.xy[0], -0.016, j.xy[1]); mapRoot.add(m);
  }
  mapAttribution = payload.attribution || 'Map: OpenStreetMap contributors';
  builtMap = id;
}

async function mapFetch(kind){
  if(source === 'live' && !document.hidden && mapMode !== 'scene'){
    try{
      const controller = new AbortController(), timer = setTimeout(() => controller.abort(), 1500);
      try{
        const r = await fetch('/api/world/' + kind, {cache: 'no-store', signal: controller.signal});
        if(r.ok){
          const p = await r.json();
          if(kind === 'map') mapAnchor.geometryUpdate(p, performance.now());
          else mapAnchor.poseUpdate(p, performance.now());
        }
      } finally { clearTimeout(timer); }
    }catch(e){}
  }
  setTimeout(() => mapFetch(kind), kind === 'map' ? 2000 : 250);
}
mapFetch('map'); mapFetch('pose');

function mapTick(now, dt){
  const m = mapAnchor.frame(now), visible = source === 'live' && mapMode !== 'scene' && m.valid;
  mapRoot.visible = visible;
  if(visible){
    buildMap(m.geometry, m.layer);
    const a = m.bearing * Math.PI / 180, c = Math.cos(a), s = Math.sin(a);
    const target = new THREE.Vector3(m.offset[0] * c - m.offset[1] * s, 0, -m.offset[0] * s - m.offset[1] * c);
    if(!mapRoot.userData.placed){
      mapRoot.position.copy(target); mapRoot.rotation.y = a; mapRoot.userData.placed = true;
    } else {
      mapRoot.position.lerp(target, 1 - Math.exp(-dt / 0.08));
      mapRoot.rotation.y += SceneCore.angleDelta(mapRoot.rotation.y, a) * (1 - Math.exp(-dt / 0.08));
    }
  }
  $('map-status').textContent = mapMode === 'scene' ? 'Map layer off' : visible ? m.reason : ('Map unavailable · ' + (m.reason || '').replaceAll('_', ' '));
  $('map-attribution').textContent = visible ? mapAttribution : '';
}

function animate(now){
  requestAnimationFrame(animate);
  if(document.hidden) return;
  const dt = lastRender ? Math.min(0.1, (now - lastRender) / 1000) : 0.033;
  lastRender = now;

  const age = received ? now - received : Infinity;
  const data = SceneCore.normalize(age < 1500 ? state : {}, age);
  mapAnchor.updateVehicleState(data.car, data.laneTelemetry);

  const egoBraking = data.car?.brakePressed || (data.car?.aEgo < -0.65);
  const blinkOn = Math.floor(now / 320) % 2 === 0;
  if(ego.userData.brakeBar) ego.userData.brakeBar.material = egoBraking ? rearLampBrake : rearLampIdle;
  if(ego.userData.leftTurn) ego.userData.leftTurn.material = (data.car?.leftBlinker && blinkOn) ? blinkerLamp : rearLampIdle;
  if(ego.userData.rightTurn) ego.userData.rightTurn.material = (data.car?.rightBlinker && blinkOn) ? blinkerLamp : rearLampIdle;

  const key = JSON.stringify([state.ts, state.perception?.sequence, data.fresh, data.objects.length, data.lines.length]);
  if(key !== packetKey){ latest = data; applySnapshot(data, now); packetKey = key; }

  for(const n of nodes.values()){
    const o = n.userData.data, h = Math.min(age / 1000, 0.08);
    const target = new THREE.Vector3(-(o.x + (o.vx || 0) * h), o.up || 0, Math.max(0.5, o.z + (o.vz || 0) * h));
    if(!n.userData.initialized){
      n.position.copy(target); n.rotation.y = -o.heading * Math.PI / 180; n.userData.initialized = true;
    } else {
      n.position.lerp(target, 1 - Math.exp(-16 * dt));
      n.rotation.y += SceneCore.angleDelta(n.rotation.y, -o.heading * Math.PI / 180) * (1 - Math.exp(-9 * dt));
    }

    const vm = n.userData.vehicleMesh;
    if(vm?.userData?.brakeMeshes){
      const bMat = o.braking ? rearLampBrake : rearLampIdle;
      for(const bm of vm.userData.brakeMeshes) bm.material = bMat;
    }
    if(vm?.userData?.bodyMeshes){
      const pMat = o.cutIn ? cutInPaint : paint;
      for(const bm of vm.userData.bodyMeshes) bm.material = pMat;
    }

    if(o.cat === 'person' && vm?.userData?.limbs){
      const walkSpeed = Math.hypot(o.vx || 0, (data.car?.vEgo || 0) + (o.vz || 0));
      const swing = walkSpeed > 0.25 ? Math.sin(now * 0.009) * 0.35 : 0;
      vm.userData.limbs.legL.rotation.x = swing;
      vm.userData.limbs.legR.rotation.x = -swing;
    }

    const labelEl = n.userData.labelEl;
    if(o.z < 90){
      const worldPos = n.position.clone().add(new THREE.Vector3(0, o.cat === 'truck' ? 2.6 : 2.0, 0));
      worldPos.project(camera);
      if(worldPos.z > 0 && worldPos.z < 1){
        const sx = (worldPos.x * 0.5 + 0.5) * innerWidth;
        const sy = (-worldPos.y * 0.5 + 0.5) * innerHeight;
        labelEl.style.display = 'block';
        labelEl.style.left = `${sx.toFixed(1)}px`;
        labelEl.style.top = `${sy.toFixed(1)}px`;
        const icon = o.cat === 'person' ? '🚶' : o.cat === 'truck' || o.cat === 'bus' ? '🚚' : '🚗';
        const warn = o.cutIn ? ' ⚠️ CUT-IN' : o.braking ? ' 🔴' : '';
        labelEl.textContent = `${icon} ${Math.round(o.speedMph || 0)} mph · ${Math.round(o.z)}m${warn}`;
        labelEl.style.borderColor = o.cutIn ? '#f59e0b' : o.braking ? '#ef4444' : 'rgba(56,189,248,0.45)';
      } else {
        labelEl.style.display = 'none';
      }
    } else {
      labelEl.style.display = 'none';
    }
  }

  mapTick(now, dt);
  controls.update();
  $('speed').textContent = age < 1500 && Number.isFinite(data.speed) ? Math.round(data.speed * 2.236936) : '—';
  $('status').textContent = age >= 1500 ? 'Telemetry unavailable' : data.fresh ? 'Pixel FSD · Live 3D Perception' : 'Openpilot Model + Radar Active';
  $('dot').className = 'dot' + (age < 1500 ? '' : ' offline');
  $('detail').textContent = `${nodes.size} tracked · ${data.lines.length} lanes · ${data.edges?.length || 0} road edges`;
  renderer.render(scene, camera);
}
requestAnimationFrame(animate);
