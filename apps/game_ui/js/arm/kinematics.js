const DEG = Math.PI / 180;
const RAD = 180 / Math.PI;

export const SEGMENT_LENGTHS = {
  base: 0.14,
  shoulder: 0.10,
  upper: 0.30,
  elbowOffset: 0.055,
  forearm: 0.235,
  wrist: 0.065,
  wrist2: 0.06,
  tool: 0.095,
};

export function matIdentity() {
  return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

export function matMultiply(a, b) {
  const out = new Array(16);
  for (let r = 0; r < 4; r += 1) {
    for (let c = 0; c < 4; c += 1) {
      out[r * 4 + c] =
        a[r * 4 + 0] * b[0 * 4 + c] +
        a[r * 4 + 1] * b[1 * 4 + c] +
        a[r * 4 + 2] * b[2 * 4 + c] +
        a[r * 4 + 3] * b[3 * 4 + c];
    }
  }
  return out;
}

export function matTranslate(x, y, z) {
  return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
}

export function matRotX(deg) {
  const c = Math.cos(deg * DEG);
  const s = Math.sin(deg * DEG);
  return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1];
}

export function matRotY(deg) {
  const c = Math.cos(deg * DEG);
  const s = Math.sin(deg * DEG);
  return [c, 0, s, 0, 0, 1, 0, 0, -s, 0, c, 0, 0, 0, 0, 1];
}

export function matRotZ(deg) {
  const c = Math.cos(deg * DEG);
  const s = Math.sin(deg * DEG);
  return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

export function transformPoint(m, p) {
  const x = Array.isArray(p) ? p[0] : p.x;
  const y = Array.isArray(p) ? p[1] : p.y;
  const z = Array.isArray(p) ? p[2] : p.z;
  return {
    x: m[0] * x + m[1] * y + m[2] * z + m[3],
    y: m[4] * x + m[5] * y + m[6] * z + m[7],
    z: m[8] * x + m[9] * y + m[10] * z + m[11],
  };
}

export function transformDir(m, p) {
  const x = Array.isArray(p) ? p[0] : p.x;
  const y = Array.isArray(p) ? p[1] : p.y;
  const z = Array.isArray(p) ? p[2] : p.z;
  return {
    x: m[0] * x + m[1] * y + m[2] * z,
    y: m[4] * x + m[5] * y + m[6] * z,
    z: m[8] * x + m[9] * y + m[10] * z,
  };
}

function add(a, b) {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function computeFK(jointsDeg) {
  const j = jointsDeg.map((v) => Number(v) || 0);
  const points = [];
  const frames = [];

  points.push({ x: 0, y: 0, z: 0 });
  points.push({ x: 0, y: 0, z: SEGMENT_LENGTHS.base });

  let frame = matRotZ(j[0]);
  frames.push(frame);
  let p = transformPoint(frame, { x: 0, y: 0, z: SEGMENT_LENGTHS.shoulder });
  p = { x: p.x + 0, y: p.y + 0, z: p.z + SEGMENT_LENGTHS.base };
  points.push(p);

  frame = matMultiply(frame, matRotX(j[1]));
  frames.push(frame);
  p = add(p, transformDir(frame, { x: 0, y: 0, z: SEGMENT_LENGTHS.upper }));
  points.push(p);

  frame = matMultiply(frame, matRotZ(j[2]));
  frames.push(frame);
  p = add(p, transformDir(frame, { x: 0, y: 0, z: SEGMENT_LENGTHS.elbowOffset }));
  points.push(p);

  frame = matMultiply(frame, matRotX(j[3]));
  frames.push(frame);
  p = add(p, transformDir(frame, { x: 0, y: 0, z: SEGMENT_LENGTHS.forearm }));
  points.push(p);

  frame = matMultiply(frame, matRotX(j[4]));
  frames.push(frame);
  p = add(p, transformDir(frame, { x: 0, y: 0, z: SEGMENT_LENGTHS.wrist }));
  points.push(p);

  frame = matMultiply(frame, matRotX(j[5]));
  frames.push(frame);
  p = add(p, transformDir(frame, { x: 0, y: 0, z: SEGMENT_LENGTHS.wrist2 }));
  points.push(p);

  frame = matMultiply(frame, matRotZ(j[6]));
  frames.push(frame);
  const tcp = add(p, transformDir(frame, { x: 0, y: 0, z: SEGMENT_LENGTHS.tool }));
  points.push(tcp);

  const toolAxis = transformDir(frame, { x: 0, y: 0, z: 1 });
  const fingerAxis = transformDir(frame, { x: 1, y: 0, z: 0 });
  const normal = transformDir(frame, { x: 0, y: 1, z: 0 });

  const r = frame;
  const sy = Math.hypot(r[0], r[4]);
  const rx = Math.atan2(r[6], r[10]) * RAD;
  const ry = Math.atan2(-r[8], sy) * RAD;
  const rz = Math.atan2(r[1], r[0]) * RAD;

  return {
    points,
    frames,
    tcp,
    rpy: { rx, ry, rz },
    toolAxis,
    fingerAxis,
    normal,
  };
}

export function poseMillimeters(fk) {
  return {
    x: fk.tcp.x * 1000,
    y: fk.tcp.y * 1000,
    z: fk.tcp.z * 1000,
    rx: fk.rpy.rx,
    ry: fk.rpy.ry,
    rz: fk.rpy.rz,
  };
}
