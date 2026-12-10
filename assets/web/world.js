'use strict';
// Monde virtuel autour du joueur, dans le casque (WebXR). Le monde réel ne se voit plus qu'à
// travers l'image du jeu ; tout autour :
//  - niveaux 1 à 3 : une prairie (herbe, fleurs, arbres, collines, nuages) ;
//  - niveaux 4 et 5 : un village détruit (maisons en ruine, feux, fumée, arbres brûlés) ; au
//    niveau 5, le château du boss se dresse déjà au loin ;
//  - niveau 6 : le château du boss (remparts, tours, donjon, douves de lave, braises).
// Tout est fabriqué ici, sans fichier 3D : une liste de triangles par monde, un seul tracé par œil.
// Repère : mètres, sol vers y = 0, le joueur à l'origine, -z devant lui au lancement.
const World = (() => {
  const VS = `#version 300 es
in vec3 pos; in vec3 col; in vec3 nrm; in vec2 ex;
uniform mat4 proj, view; uniform float t, lift;
out vec3 vCol; out vec3 vN; out float vKind, vDist, vFlick;
void main() {
  vec3 p = pos;
  float k = ex.x, ph = ex.y;
  if (k > 3.5 && k < 4.5) {  // herbe, fleurs, drapeaux : le haut ondule au vent
    p.x += sin(t * 1.7 + ph * 6.283) * 0.06;
    p.z += cos(t * 1.3 + ph * 6.283) * 0.04;
  }
  if (k > 2.5 && k < 3.5) {  // braise qui monte, puis repart du sol
    p.y += mod(t * 0.8 + ph * 14.0, 14.0);
    p.x += sin(t * 0.9 + ph * 20.0) * 0.4;
  }
  vFlick = (k > 1.5 && k < 3.5) ? 0.78 + 0.22 * sin(t * 9.0 + ph * 40.0) * sin(t * 5.3 + ph * 13.0) : 1.0;
  p.y += lift;
  vec4 vp = view * vec4(p, 1.0);
  vDist = length(vp.xyz);
  gl_Position = proj * vp;
  vCol = col; vN = nrm; vKind = k;
}`;
  const FS = `#version 300 es
precision mediump float;
in vec3 vCol; in vec3 vN; in float vKind, vDist, vFlick;
uniform vec3 sunDir, sunCol, ambient, fogCol; uniform float fogDensity;
out vec4 o;
void main() {
  if (vKind > 4.5) { o = vec4(vCol, 1.0); return; }  // ciel, soleil, lune : ni lumière ni brume
  vec3 c;
  bool glow = vKind > 0.5 && vKind < 3.5;
  if (glow) c = vCol * vFlick;
  else c = vCol * (ambient + sunCol * max(dot(normalize(vN), sunDir), 0.0));
  float f = 1.0 - exp(-vDist * fogDensity);
  if (glow) f *= 0.4;  // le feu se voit à travers la fumée
  o = vec4(mix(c, fogCol, f), 1.0);
}`;
  // Sortes de sommets (attribut ex.x) : 0 éclairé, 1 lumineux, 2 lumineux qui vacille (feu, lave),
  // 3 braise qui monte, 4 éclairé qui ondule, 5 ciel.
  const LIT = 0, GLOW = 1, FIRE = 2, EMBER = 3, SWAY = 4, SKY = 5;

  // ---------- Petits outils ----------
  function rng(seed) {
    let s = seed >>> 0;
    return () => {
      s = (s + 0x6D2B79F5) >>> 0;
      let x = s;
      x = Math.imul(x ^ (x >>> 15), x | 1);
      x ^= x + Math.imul(x ^ (x >>> 7), x | 61);
      return ((x ^ (x >>> 14)) >>> 0) / 4294967296;
    };
  }
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
  const mix = (a, b, f) => [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
  const smooth = (e0, e1, x) => { const u = Math.min(1, Math.max(0, (x - e0) / (e1 - e0))); return u * u * (3 - 2 * u); };
  function rotate3(p, r) {
    let [x, y, z] = p;
    if (r[0]) { const c = Math.cos(r[0]), s = Math.sin(r[0]); [y, z] = [y * c - z * s, y * s + z * c]; }
    if (r[2]) { const c = Math.cos(r[2]), s = Math.sin(r[2]); [x, y] = [x * c - y * s, x * s + y * c]; }
    if (r[1]) { const c = Math.cos(r[1]), s = Math.sin(r[1]); [x, z] = [x * c + z * s, -x * s + z * c]; }
    return [x, y, z];
  }

  // Liste de triangles : position, couleur, normale, (sorte, phase) par sommet.
  class Builder {
    constructor(seed) { this.d = []; this.r = rng(seed); }
    rand(a = 0, b = 1) { return a + (b - a) * this.r(); }
    jit(c, a = 0.08) { const f = 1 + this.rand(-a, a); return [c[0] * f, c[1] * f, c[2] * f]; }
    // o.from : point dont la normale s'éloigne (par défaut très bas : normale vers le haut).
    tri(a, b, c, col, o = {}) {
      let n = norm(cross(sub(b, a), sub(c, a)));
      const cx = (a[0] + b[0] + c[0]) / 3, cy = (a[1] + b[1] + c[1]) / 3, cz = (a[2] + b[2] + c[2]) / 3;
      const f = o.from || [cx, -1e4, cz];
      if (n[0] * (cx - f[0]) + n[1] * (cy - f[1]) + n[2] * (cz - f[2]) < 0) n = [-n[0], -n[1], -n[2]];
      const cols = Array.isArray(col[0]) ? col : [col, col, col];
      const k = o.kind || 0, kinds = o.kinds || [k, k, k], ph = o.phase || 0;
      const P = [a, b, c];
      for (let i = 0; i < 3; i++)
        this.d.push(P[i][0], P[i][1], P[i][2], cols[i][0], cols[i][1], cols[i][2], n[0], n[1], n[2], kinds[i], ph);
    }
    quad(p0, p1, p2, p3, col, o) { this.tri(p0, p1, p2, col, o); this.tri(p0, p2, p3, col, o); }
    // Pavé de centre c, tailles s, tourné de o.rot = [rx, ry, rz] ; o.topCol : couleur du dessus.
    box(c, s, col, o = {}) {
      const r = o.rot || [0, 0, 0], h = [s[0] / 2, s[1] / 2, s[2] / 2];
      const P = (x, y, z) => { const p = rotate3([x * h[0], y * h[1], z * h[2]], r); return [c[0] + p[0], c[1] + p[1], c[2] + p[2]]; };
      const v = [P(-1, -1, -1), P(1, -1, -1), P(1, 1, -1), P(-1, 1, -1), P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1)];
      const faces = [[0, 1, 2, 3], [5, 4, 7, 6], [4, 0, 3, 7], [1, 5, 6, 2], [3, 2, 6, 7], [4, 5, 1, 0]];
      const oo = Object.assign({}, o, { from: c });
      faces.forEach((f, i) => this.quad(v[f[0]], v[f[1]], v[f[2]], v[f[3]], i === 4 && o.topCol ? o.topCol : col, oo));
    }
    // Tronc de cône de A (rayon r0) à B (rayon r1) ; r1 = 0 : cône.
    tube(A, B, r0, r1, seg, col, o = {}) {
      const d = norm(sub(B, A)), up = Math.abs(d[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
      const u = norm(cross(d, up)), w = cross(d, u);
      const ring = (C, r, i) => {
        const a = (i / seg) * 2 * Math.PI, ca = Math.cos(a), sa = Math.sin(a);
        return [C[0] + r * (ca * u[0] + sa * w[0]), C[1] + r * (ca * u[1] + sa * w[1]), C[2] + r * (ca * u[2] + sa * w[2])];
      };
      const mid = [(A[0] + B[0]) / 2, (A[1] + B[1]) / 2, (A[2] + B[2]) / 2];
      const side = Object.assign({}, o, { from: mid }), cap = Object.assign({}, o, { from: A });
      for (let i = 0; i < seg; i++) {
        const c = typeof col === 'function' ? col(i) : col;
        const a0 = ring(A, r0, i), a1 = ring(A, r0, i + 1);
        if (r1 > 0) {
          const b0 = ring(B, r1, i), b1 = ring(B, r1, i + 1);
          this.quad(a0, a1, b1, b0, c, side);
          if (o.cap !== false) this.tri(B, b0, b1, o.capCol || c, cap);
        } else {
          this.tri(a0, a1, B, c, side);
        }
      }
    }
    // Boule (ou ellipsoïde de rayons R) à facettes.
    blob(C, R, col, o = {}, rings = 5, segs = 8) {
      const P = (i, j) => {
        const th = (i / rings) * Math.PI, ph = (j / segs) * 2 * Math.PI;
        return [C[0] + R[0] * Math.sin(th) * Math.cos(ph), C[1] + R[1] * Math.cos(th), C[2] + R[2] * Math.sin(th) * Math.sin(ph)];
      };
      const oo = Object.assign({}, o, { from: C });
      for (let i = 0; i < rings; i++)
        for (let j = 0; j < segs; j++) {
          const c = typeof col === 'function' ? col(i, j) : col;
          const p00 = P(i, j), p01 = P(i, j + 1), p10 = P(i + 1, j), p11 = P(i + 1, j + 1);
          if (i > 0) this.tri(p00, p01, p11, c, oo);
          if (i < rings - 1) this.tri(p00, p11, p10, c, oo);
        }
    }
    // Disque plat tourné vers l'origine (soleil, lune), à la distance de |dir|.
    disc(dir, radius, col, kind = SKY) {
      const C = dir, d = norm(dir), u = norm(cross(d, [0, 1, 0])), w = cross(u, d);
      for (let i = 0; i < 24; i++) {
        const a0 = (i / 24) * 2 * Math.PI, a1 = ((i + 1) / 24) * 2 * Math.PI;
        const p = (a) => [C[0] + radius * (Math.cos(a) * u[0] + Math.sin(a) * w[0]), C[1] + radius * (Math.cos(a) * u[1] + Math.sin(a) * w[1]),
                          C[2] + radius * (Math.cos(a) * u[2] + Math.sin(a) * w[2])];
        this.tri(C, p(a0), p(a1), col, { kind });
      }
    }
    // Ciel : dôme dégradé de l'horizon au zénith.
    sky(horizon, zenith, below) {
      const R = 420, rings = 16, segs = 24;
      const P = (i, j) => {
        const th = (i / rings) * Math.PI, ph = (j / segs) * 2 * Math.PI;
        return [R * Math.sin(th) * Math.cos(ph), R * Math.cos(th), R * Math.sin(th) * Math.sin(ph)];
      };
      const C = (p) => { const e = p[1] / R; return e >= 0 ? mix(horizon, zenith, Math.pow(e, 0.6)) : mix(horizon, below, Math.min(1, -e * 4)); };
      for (let i = 0; i < rings; i++)
        for (let j = 0; j < segs; j++) {
          const p00 = P(i, j), p01 = P(i, j + 1), p10 = P(i + 1, j), p11 = P(i + 1, j + 1);
          if (i > 0) this.tri(p00, p01, p11, [C(p00), C(p01), C(p11)], { kind: SKY });
          if (i < rings - 1) this.tri(p00, p11, p10, [C(p00), C(p11), C(p10)], { kind: SKY });
        }
    }
    // Sol : grille polaire (fine près du joueur), hauteur et couleur données par des fonctions.
    ground(R, heightAt, colorAt) {
      const rings = 56, segs = 96;
      const P = (i, j) => {
        const r = R * Math.pow(i / rings, 1.7), a = (j / segs) * 2 * Math.PI, x = r * Math.cos(a), z = r * Math.sin(a);
        return [x, heightAt(x, z), z];
      };
      for (let i = 0; i < rings; i++)
        for (let j = 0; j < segs; j++) {
          const p00 = P(i, j), p01 = P(i, j + 1), p10 = P(i + 1, j), p11 = P(i + 1, j + 1);
          const cx = (p00[0] + p11[0]) / 2, cz = (p00[2] + p11[2]) / 2;
          const c = colorAt(cx, cz, this);
          if (i > 0) this.tri(p00, p11, p01, c.col || c, { kind: c.kind || LIT });
          this.tri(p00, p10, p11, this.jit(c.col || c, 0.04), { kind: c.kind || LIT });
        }
    }
    // Ruban posé au sol le long d'une ligne (rivière de lave, chemin).
    ribbon(pts, width, col, heightAt, o = {}) {
      for (let i = 0; i + 1 < pts.length; i++) {
        const a = pts[i], b = pts[i + 1], d = norm([b[0] - a[0], 0, b[1] - a[1]]), n = [-d[2] * width / 2, 0, d[0] * width / 2];
        const P = (p, s) => { const x = p[0] + s * n[0], z = p[1] + s * n[2]; return [x, heightAt(x, z) + 0.04, z]; };
        this.quad(P(a, -1), P(b, -1), P(b, 1), P(a, 1), typeof col === 'function' ? col(i) : col, Object.assign({ phase: this.r() }, o));
      }
    }
  }

  // ---------- Éléments réutilisables ----------
  function tree(b, x, z, y, s) {
    const h = b.rand(2.2, 3.6) * s;
    b.tube([x, y - 0.2, z], [x, y + h, z], 0.22 * s, 0.14 * s, 6, b.jit([0.36, 0.24, 0.14]));
    const n = 2 + Math.floor(b.rand(0, 3));
    for (let i = 0; i < n; i++) {
      const r = b.rand(1.3, 2.1) * s;
      b.blob([x + b.rand(-0.8, 0.8) * s, y + h + b.rand(-0.2, 1.2) * s, z + b.rand(-0.8, 0.8) * s], [r, r * 0.85, r],
             () => b.jit([0.2, 0.48, 0.16], 0.15), {}, 4, 7);
    }
  }
  function pine(b, x, z, y, s) {
    b.tube([x, y - 0.2, z], [x, y + 1.2 * s, z], 0.2 * s, 0.16 * s, 6, [0.33, 0.22, 0.13]);
    for (let i = 0; i < 3; i++) {
      const base = y + (1 + i * 1.3) * s;
      b.tube([x, base, z], [x, base + 2.6 * s, z], (2 - i * 0.5) * s, 0, 8, () => b.jit([0.12, 0.33, 0.17], 0.1));
    }
  }
  function deadTree(b, x, z, y, s, col) {
    const h = b.rand(3, 6) * s, top = [x + b.rand(-0.4, 0.4), y + h, z + b.rand(-0.4, 0.4)];
    b.tube([x, y - 0.2, z], top, 0.24 * s, 0.07 * s, 6, col);
    const n = 3 + Math.floor(b.rand(0, 3));
    for (let i = 0; i < n; i++) {
      const f = b.rand(0.45, 0.9), a = b.rand(0, 2 * Math.PI), len = b.rand(0.9, 2.0) * s;
      const P = [x + (top[0] - x) * f, y + h * f, z + (top[2] - z) * f];
      b.tube(P, [P[0] + Math.cos(a) * len, P[1] + len * b.rand(0.3, 0.9), P[2] + Math.sin(a) * len], 0.07 * s, 0.02 * s, 4, col);
    }
  }
  function fire(b, x, y, z, s, embers) {
    const n = 3 + Math.floor(b.rand(0, 3));
    for (let i = 0; i < n; i++) {
      const px = x + b.rand(-0.5, 0.5) * s, pz = z + b.rand(-0.5, 0.5) * s, h = b.rand(0.8, 1.7) * s;
      b.tube([px, y, pz], [px + b.rand(-0.15, 0.15), y + h, pz + b.rand(-0.15, 0.15)], b.rand(0.25, 0.55) * s, 0, 6,
             i % 2 ? [1.0, 0.45, 0.08] : [1.0, 0.78, 0.2], { kind: FIRE, phase: b.r() });
    }
    for (let i = 0; i < embers; i++) ember(b, x + b.rand(-1.5, 1.5) * s, y, z + b.rand(-1.5, 1.5) * s);
  }
  function ember(b, x, y, z) {
    const e = 0.05;
    b.tri([x - e, y, z], [x + e, y, z], [x, y + 2 * e, z], b.r() < 0.5 ? [1.0, 0.5, 0.1] : [1.0, 0.8, 0.3], { kind: EMBER, phase: b.r() });
  }
  function smoke(b, x, y, z, s) {
    for (let i = 0; i < 10; i++) {
      const f = i / 9, r = (0.8 + 2.4 * f) * s;
      b.blob([x + f * 6 * s + b.rand(-0.4, 0.4), y + i * 1.6 * s, z + b.rand(-0.4, 0.4)], [r, r * 0.8, r],
             () => b.jit(mix([0.22, 0.21, 0.21], [0.45, 0.43, 0.42], f), 0.06), {}, 4, 7);
    }
  }
  function rock(b, x, z, y, s, col) {
    b.blob([x, y + 0.2 * s, z], [s * b.rand(0.6, 1.2), s * b.rand(0.35, 0.7), s * b.rand(0.6, 1.2)], () => b.jit(col, 0.12), {}, 3, 6);
  }

  // Château : centre (cx, cz), sol en y, échelle s, l'entrée face au joueur (+z).
  function castle(b, cx, cz, y, s, dark) {
    const stone = dark ? [0.16, 0.14, 0.17] : [0.5, 0.46, 0.5], roof = dark ? [0.22, 0.05, 0.07] : [0.5, 0.08, 0.12];
    const W = 40 * s, D = 30 * s, H = 9 * s, T = 2 * s, gate = 6 * s;
    const S = (c) => b.jit(c, 0.06);
    const merlons = (x0, z0, x1, z1, top) => {
      const len = Math.hypot(x1 - x0, z1 - z0), n = Math.floor(len / (2 * s)), yaw = -Math.atan2(z1 - z0, x1 - x0);
      for (let i = 0; i < n; i++) {
        const f = (i + 0.5) / n;
        b.box([x0 + (x1 - x0) * f, top + 0.6 * s, z0 + (z1 - z0) * f], [1.1 * s, 1.2 * s, T], S(stone), { rot: [0, yaw, 0] });
      }
    };
    const wall = (x0, z0, x1, z1) => {
      const len = Math.hypot(x1 - x0, z1 - z0), yaw = -Math.atan2(z1 - z0, x1 - x0);
      b.box([(x0 + x1) / 2, y + H / 2, (z0 + z1) / 2], [len, H, T], S(stone), { rot: [0, yaw, 0] });
      merlons(x0, z0, x1, z1, y + H);
    };
    const xl = cx - W / 2, xr = cx + W / 2, zb = cz - D / 2, zf = cz + D / 2;
    wall(xl, zb, xr, zb);
    wall(xl, zb, xl, zf);
    wall(xr, zb, xr, zf);
    wall(xl, zf, cx - gate / 2, zf);
    wall(cx + gate / 2, zf, xr, zf);
    // Tours d'angle : rondes, créneaux, toit pointu et bannière.
    const tower = (x, z, r, h, flag) => {
      b.tube([x, y - 0.5, z], [x, y + h, z], r, r, 12, () => S(stone), { capCol: stone });
      for (let i = 0; i < 8; i++) {
        const a = (i / 8) * 2 * Math.PI;
        b.box([x + Math.cos(a) * r * 0.9, y + h + 0.6 * s, z + Math.sin(a) * r * 0.9], [1.1 * s, 1.2 * s, 0.9 * s], S(stone), { rot: [0, -a, 0] });
      }
      b.tube([x, y + h + 1.2 * s, z], [x, y + h + 7.5 * s, z], r * 1.1, 0, 12, () => S(roof));
      if (flag) {
        const top = y + h + 7.5 * s;
        b.tube([x, top - 0.5 * s, z], [x, top + 3 * s, z], 0.08 * s, 0.08 * s, 4, [0.1, 0.1, 0.1]);
        const p = (dx, dy) => [x + dx * s, top + dy * s, z];
        b.quad(p(0, 2.9), p(2.4, 2.6), p(2.4, 1.5), p(0, 1.4), [0.7, 0.05, 0.05], { kinds: [LIT, SWAY, SWAY], phase: b.r(), from: [x, top, z - 5] });
      }
    };
    tower(xl, zb, 3.5 * s, 14 * s, true);
    tower(xr, zb, 3.5 * s, 14 * s, true);
    tower(xl, zf, 3.5 * s, 14 * s, true);
    tower(xr, zf, 3.5 * s, 14 * s, true);
    // Porte : deux tours, linteau, herse, lueur rouge derrière.
    tower(cx - gate / 2 - 2.5 * s, zf + 0.5 * s, 2.6 * s, 12 * s, false);
    tower(cx + gate / 2 + 2.5 * s, zf + 0.5 * s, 2.6 * s, 12 * s, false);
    b.box([cx, y + H - 1.5 * s, zf], [gate + 1, 3 * s, T], S(stone));
    b.box([cx, y + (H - 3 * s) / 2, zf - T], [gate, H - 3 * s, 0.3], [1.0, 0.25, 0.05], { kind: FIRE, phase: 0.3 });
    for (let i = 0; i < 6; i++)
      b.box([cx - gate / 2 + (i + 0.5) * gate / 6, y + (H - 3 * s) / 2, zf + 0.2], [0.18 * s, H - 3 * s, 0.18 * s], [0.08, 0.07, 0.07]);
    for (let j = 1; j < 4; j++) b.box([cx, y + j * (H - 3 * s) / 4, zf + 0.2], [gate, 0.15 * s, 0.15 * s], [0.08, 0.07, 0.07]);
    // Donjon et sa tour, fenêtres allumées.
    const kw = 14 * s, kd = 12 * s, kh = 24 * s, kz = cz - 3 * s;
    b.box([cx, y + kh / 2, kz], [kw, kh, kd], S(stone));
    merlons(cx - kw / 2, kz + kd / 2, cx + kw / 2, kz + kd / 2, y + kh);
    merlons(cx - kw / 2, kz - kd / 2, cx + kw / 2, kz - kd / 2, y + kh);
    merlons(cx - kw / 2, kz - kd / 2, cx - kw / 2, kz + kd / 2, y + kh);
    merlons(cx + kw / 2, kz - kd / 2, cx + kw / 2, kz + kd / 2, y + kh);
    b.tube([cx, y + kh, kz], [cx, y + kh + 10 * s, kz], 3 * s, 3 * s, 12, () => S(stone), { capCol: stone });
    b.tube([cx, y + kh + 10 * s, kz], [cx, y + kh + 19 * s, kz], 3.4 * s, 0, 12, () => S(roof));
    for (let r = 0; r < 3; r++)
      for (let c = 0; c < 3; c++)
        b.box([cx + (c - 1) * 4 * s, y + (9 + r * 5) * s, kz + kd / 2 + 0.1], [1.1 * s, 2 * s, 0.3], [1.0, 0.55, 0.12], { kind: FIRE, phase: b.r() });
    b.box([cx, y + kh + 6 * s, kz + 3 * s], [1.2 * s, 2.2 * s, 0.4], [1.0, 0.4, 0.1], { kind: FIRE, phase: b.r() });
    if (dark) return;
    // Torches sur le rempart avant.
    for (const x of [xl + 4 * s, cx - gate / 2 - 6 * s, cx + gate / 2 + 6 * s, xr - 4 * s]) {
      b.tube([x, y + H + 1.2 * s, zf + T / 2 + 0.3], [x, y + H + 2.6 * s, zf + T / 2 + 0.3], 0.1, 0.1, 4, [0.2, 0.12, 0.08]);
      b.tube([x, y + H + 2.6 * s, zf + T / 2 + 0.3], [x, y + H + 3.6 * s, zf + T / 2 + 0.3], 0.3, 0, 6, [1.0, 0.6, 0.15], { kind: FIRE, phase: b.r() });
    }
    // Douves de lave tout autour, pont devant la porte.
    const m0 = 3 * s, m1 = 8 * s;
    const ring = [[xl - m1, zb - m1, xr + m1, zb - m0], [xl - m1, zf + m0, xr + m1, zf + m1], [xl - m1, zb - m0, xl - m0, zf + m0], [xr + m0, zb - m0, xr + m1, zf + m0]];
    for (const [x0, z0, x1, z1] of ring) {
      const nx = Math.ceil((x1 - x0) / 4), nz = Math.ceil((z1 - z0) / 4);
      for (let i = 0; i < nx; i++)
        for (let j = 0; j < nz; j++) {
          const a = x0 + (i * (x1 - x0)) / nx, c = z0 + (j * (z1 - z0)) / nz, e = x0 + ((i + 1) * (x1 - x0)) / nx, f = z0 + ((j + 1) * (z1 - z0)) / nz;
          b.quad([a, y + 0.05, c], [e, y + 0.05, c], [e, y + 0.05, f], [a, y + 0.05, f], b.jit([1.0, 0.32, 0.04], 0.15), { kind: FIRE, phase: b.r() });
        }
    }
    b.box([cx, y + 0.35, zf + (m0 + m1) / 2], [gate - 0.6, 0.5, m1 - m0 + 2], [0.22, 0.14, 0.09]);
  }

  // ---------- Les trois mondes ----------
  function meadow() {
    const b = new Builder(11);
    const heightAt = (x, z) => {
      const d = Math.hypot(x, z);
      return smooth(8, 45, d) * (1.1 * Math.sin(x * 0.07) + 0.9 * Math.cos(z * 0.06) + 0.6 * Math.sin((x + z) * 0.11) + 1.2) +
             smooth(90, 150, d) * 25 * (0.6 + 0.4 * Math.sin(Math.atan2(z, x) * 5));
    };
    b.sky([0.78, 0.88, 0.98], [0.32, 0.55, 0.92], [0.5, 0.6, 0.45]);
    b.disc([150, 210, -200], 14, [1.0, 0.97, 0.82]);
    b.ground(170, heightAt, (x, z, bb) => {
      const d = Math.hypot(x, z), m = smooth(100, 160, d);
      return bb.jit(mix([0.32, 0.62, 0.22], [0.35, 0.5, 0.36], m), 0.12);
    });
    for (let i = 0; i < 90; i++) {
      const a = b.rand(0, 2 * Math.PI), d = b.rand(12, 85), x = Math.cos(a) * d, z = Math.sin(a) * d;
      (b.r() < 0.35 ? pine : tree)(b, x, z, heightAt(x, z), b.rand(0.8, 1.3));
    }
    for (let i = 0; i < 25; i++) {
      const a = b.rand(0, 2 * Math.PI), d = b.rand(5, 50), x = Math.cos(a) * d, z = Math.sin(a) * d;
      rock(b, x, z, heightAt(x, z), b.rand(0.3, 1.0), [0.52, 0.52, 0.5]);
    }
    // Herbe : brins qui ondulent (le haut seulement), plus serrés près du joueur.
    for (let i = 0; i < 14000; i++) {
      const a = b.rand(0, 2 * Math.PI), d = 2.2 + 28 * Math.pow(b.r(), 1.8), x = Math.cos(a) * d, z = Math.sin(a) * d, y = heightAt(x, z);
      const h = b.rand(0.22, 0.5), w = 0.035, yaw = b.rand(0, Math.PI), dx = Math.cos(yaw) * w, dz = Math.sin(yaw) * w;
      const c = b.jit([0.3, 0.6, 0.2], 0.2);
      b.tri([x - dx, y, z - dz], [x + dx, y, z + dz], [x + b.rand(-0.08, 0.08), y + h, z + b.rand(-0.08, 0.08)],
            [c, c, mix(c, [0.75, 0.85, 0.4], 0.4)], { kinds: [LIT, LIT, SWAY], phase: b.r(), from: [x, y - 10, z] });
    }
    // Fleurs : tige et corolle (deux carrés croisés), qui ondulent.
    const petals = [[0.95, 0.2, 0.2], [1.0, 0.85, 0.2], [0.98, 0.98, 0.98], [0.65, 0.35, 0.9], [0.35, 0.5, 1.0], [1.0, 0.5, 0.75]];
    for (let i = 0; i < 2000; i++) {
      const a = b.rand(0, 2 * Math.PI), d = 2.4 + 24 * Math.pow(b.r(), 1.5), x = Math.cos(a) * d, z = Math.sin(a) * d, y = heightAt(x, z);
      const h = b.rand(0.25, 0.5), ph = b.r(), col = petals[Math.floor(b.r() * petals.length)], e = b.rand(0.06, 0.1);
      b.tri([x - 0.01, y, z], [x + 0.01, y, z], [x, y + h, z], [0.25, 0.5, 0.18], { kinds: [LIT, LIT, SWAY], phase: ph, from: [x, y - 10, z] });
      const t = [x, y + h, z], o = { kind: SWAY, phase: ph, from: [x, y - 10, z] };
      b.quad([t[0] - e, t[1], t[2] - e], [t[0] + e, t[1], t[2] - e], [t[0] + e, t[1], t[2] + e], [t[0] - e, t[1], t[2] + e], col, o);
      b.quad([t[0], t[1] - e * 0.6, t[2]], [t[0] + e * 1.2, t[1], t[2]], [t[0], t[1] + e * 0.6, t[2]], [t[0] - e * 1.2, t[1], t[2]], col, o);
      b.tri([t[0] - e / 3, t[1] + 0.01, t[2]], [t[0] + e / 3, t[1] + 0.01, t[2]], [t[0], t[1] + 0.01, t[2] + e / 3], [1.0, 0.8, 0.1], o);
    }
    for (let i = 0; i < 16; i++) {
      const a = b.rand(0, 2 * Math.PI), d = b.rand(80, 220), x = Math.cos(a) * d, z = Math.sin(a) * d, y = b.rand(40, 70);
      for (let k = 0; k < 4; k++) {
        const r = b.rand(5, 11);
        b.blob([x + b.rand(-10, 10), y + b.rand(-2, 2), z + b.rand(-6, 6)], [r * 1.5, r * 0.6, r], () => b.jit([0.97, 0.97, 1.0], 0.03), {}, 4, 8);
      }
    }
    return { data: b.d, fog: [0.78, 0.88, 0.98], fogDensity: 0.006, sun: norm([0.4, 0.75, -0.55]), sunCol: [0.75, 0.72, 0.6], ambient: [0.5, 0.55, 0.62] };
  }

  function village(level) {
    const b = new Builder(23);
    const heightAt = (x, z) => {
      const d = Math.hypot(x, z);
      return smooth(10, 60, d) * (0.6 * Math.sin(x * 0.05) + 0.5 * Math.cos(z * 0.07) + 0.6) + smooth(110, 160, d) * 30 * (0.5 + 0.5 * Math.sin(Math.atan2(z, x) * 7));
    };
    b.sky([0.86, 0.45, 0.24], [0.18, 0.15, 0.24], [0.3, 0.2, 0.15]);
    b.disc([-220, 45, -160], 18, [1.0, 0.55, 0.25]);
    b.ground(170, heightAt, (x, z, bb) => {
      const n = Math.sin(x * 0.31 + Math.cos(z * 0.23) * 2) + Math.cos(z * 0.27 - x * 0.11);
      const c = n > 0.9 ? [0.4, 0.36, 0.2] : n < -1.0 ? [0.17, 0.16, 0.15] : [0.33, 0.27, 0.2];
      return bb.jit(c, 0.12);
    });
    const stone = [0.56, 0.5, 0.44], char = [0.12, 0.1, 0.09], wood = [0.2, 0.13, 0.08];
    // Maisons en ruine, en cercle autour du joueur, porte tournée vers lui.
    const houses = 16;
    for (let i = 0; i < houses; i++) {
      const a = (i / houses) * 2 * Math.PI + b.rand(-0.12, 0.12), d = b.rand(11, 34) + (i % 2) * 8;
      const hx = Math.cos(a) * d, hz = Math.sin(a) * d, y = heightAt(hx, hz), yaw = -a - Math.PI / 2;
      const W = b.rand(4, 7), Dp = b.rand(4, 6), H = b.rand(2.6, 3.6), T = 0.35;
      const L = (lx, lz) => { const p = rotate3([lx, 0, lz], [0, yaw, 0]); return [hx + p[0], hz + p[2]]; };
      const wallLine = (x0, z0, x1, z1, door) => {
        const len = Math.hypot(x1 - x0, z1 - z0), n = Math.max(2, Math.ceil(len / 0.9));
        for (let k = 0; k < n; k++) {
          if (door && k === Math.floor(n / 2)) continue;
          if (k > 0 && k < n - 1 && b.r() < 0.15) continue;
          const f = (k + 0.5) / n, h = H * (k === 0 || k === n - 1 ? b.rand(0.6, 1) : b.rand(0.15, 1));
          const p = L(x0 + (x1 - x0) * f, z0 + (z1 - z0) * f), wyaw = yaw - Math.atan2(z1 - z0, x1 - x0);
          b.box([p[0], y + h / 2 - 0.1, p[1]], [len / n + 0.02, h, T], b.jit(stone, 0.1), { rot: [0, wyaw, 0], topCol: char });
        }
      };
      wallLine(-W / 2, Dp / 2, W / 2, Dp / 2, true);
      wallLine(-W / 2, -Dp / 2, W / 2, -Dp / 2, false);
      wallLine(-W / 2, -Dp / 2, -W / 2, Dp / 2, false);
      wallLine(W / 2, -Dp / 2, W / 2, Dp / 2, false);
      if (b.r() < 0.6) {  // poutres calcinées
        for (let k = 0; k < 4; k++) {
          const p = L(b.rand(-W / 3, W / 3), b.rand(-Dp / 3, Dp / 3));
          b.box([p[0], y + H * b.rand(0.5, 1.0), p[1]], [0.2, 0.2, Dp + 0.6], char, { rot: [b.rand(-0.5, 0.5), yaw + b.rand(-0.3, 0.3), b.rand(-0.4, 0.4)] });
        }
      }
      if (b.r() < 0.45) {  // pan de toit effondré
        const p = L(b.rand(-1, 1), b.rand(-1, 1));
        b.box([p[0], y + H * 0.55, p[1]], [W * 0.7, 0.15, Dp * 0.5], b.jit([0.45, 0.2, 0.14]), { rot: [b.rand(0.4, 0.8), yaw, b.rand(-0.2, 0.2)] });
      }
      for (let k = 0; k < 16; k++) {  // gravats
        const p = L(b.rand(-W / 2 - 1.5, W / 2 + 1.5), b.rand(-Dp / 2 - 1.5, Dp / 2 + 1.5)), s = b.rand(0.2, 0.55);
        b.box([p[0], y + s / 3, p[1]], [s, s * 0.7, s * b.rand(0.7, 1.3)], b.jit(stone, 0.15), { rot: [b.rand(0, 1), b.rand(0, 3), b.rand(0, 1)] });
      }
      const burning = b.r() < 0.5;
      if (burning) fire(b, hx, y, hz, 1, 40);
      if (burning || b.r() < 0.3) smoke(b, hx, y + H, hz, 1);
    }
    for (let i = 0; i < 30; i++) {
      const a = b.rand(0, 2 * Math.PI), d = b.rand(6, 70), x = Math.cos(a) * d, z = Math.sin(a) * d;
      deadTree(b, x, z, heightAt(x, z), b.rand(0.8, 1.3), b.jit([0.1, 0.08, 0.07], 0.2));
    }
    for (let i = 0; i < 14; i++) {  // tonneaux, debout ou renversés
      const a = b.rand(0, 2 * Math.PI), d = b.rand(4, 25), x = Math.cos(a) * d, z = Math.sin(a) * d, y = heightAt(x, z);
      if (b.r() < 0.5) b.tube([x, y, z], [x, y + 0.9, z], 0.35, 0.35, 8, b.jit(wood, 0.2));
      else { const t = b.rand(0, Math.PI); b.tube([x, y + 0.35, z], [x + Math.cos(t) * 0.9, y + 0.35, z + Math.sin(t) * 0.9], 0.35, 0.35, 8, b.jit(wood, 0.2)); }
    }
    // Puits en ruine sur la place.
    b.tube([5, heightAt(5, 5) - 0.1, 5], [5, heightAt(5, 5) + 0.8, 5], 0.9, 0.9, 10, () => b.jit(stone, 0.1), { capCol: [0.05, 0.05, 0.06] });
    b.box([5, heightAt(5, 5) + 1.6, 5.6], [0.15, 1.8, 0.15], char, { rot: [0.3, 0, 0.1] });
    for (let i = 0; i < 60; i++) ember(b, b.rand(-30, 30), 0, b.rand(-30, 30));
    if (level >= 5) {  // le château du boss au loin
      castle(b, 0, -175, heightAt(0, -175), 1.4, true);
      for (let i = 0; i < 6; i++) fire(b, b.rand(-30, 30), heightAt(0, -150), -150 + b.rand(-8, 8), 2, 0);
    }
    return { data: b.d, fog: [0.5, 0.33, 0.27], fogDensity: 0.014, sun: norm([-0.7, 0.3, -0.5]), sunCol: [0.85, 0.5, 0.3], ambient: [0.36, 0.3, 0.32] };
  }

  function bossCastle() {
    const b = new Builder(37);
    const heightAt = (x, z) => {
      const d = Math.hypot(x, z), dc = Math.hypot(x, z + 55);
      return smooth(40, 80, Math.min(d + 30, dc)) * (0.8 * Math.sin(x * 0.08) + 0.7 * Math.cos(z * 0.09) + 0.5) +
             smooth(100, 150, d) * 18 * (0.6 + 0.4 * Math.sin(Math.atan2(z, x) * 9));
    };
    b.sky([0.42, 0.07, 0.05], [0.04, 0.02, 0.04], [0.1, 0.03, 0.02]);
    b.disc([-100, 140, -260], 30, [0.95, 0.25, 0.15]);
    b.ground(170, heightAt, (x, z, bb) => bb.jit(Math.sin(x * 0.5) * Math.cos(z * 0.43) > 0.6 ? [0.17, 0.12, 0.11] : [0.12, 0.1, 0.1], 0.15));
    // Rivières de lave qui serpentent (jamais sous le joueur).
    for (let k = 0; k < 4; k++) {
      const pts = [], a0 = b.rand(0, 2 * Math.PI), off = b.rand(9, 30);
      for (let i = -40; i <= 40; i++) {
        const u = i * 3, w = off + 5 * Math.sin(u * 0.08 + k);
        pts.push([Math.cos(a0) * u - Math.sin(a0) * w, Math.sin(a0) * u + Math.cos(a0) * w]);
      }
      b.ribbon(pts, b.rand(1.4, 2.6), () => b.jit([1.0, 0.34, 0.05], 0.2), heightAt, { kind: FIRE });
    }
    castle(b, 0, -55, heightAt(0, -55), 1, false);
    // Chemin dallé jusqu'à la porte, bordé de pieux.
    for (let z = -3; z > -38; z -= 0.9) {
      for (let x = -1.5; x <= 1.5; x += 1.0) {
        const px = x + b.rand(-0.1, 0.1), pz = z + b.rand(-0.1, 0.1);
        b.box([px, heightAt(px, pz) + 0.04, pz], [0.85, 0.1, 0.8], b.jit([0.25, 0.23, 0.24], 0.12), { rot: [0, b.rand(-0.1, 0.1), 0] });
      }
      if (Math.round(-z / 0.9) % 3 === 0)
        for (const side of [-1, 1]) {
          const px = side * 3, y = heightAt(px, z);
          b.tube([px, y - 0.2, z], [px + side * 0.25, y + 1.6, z], 0.1, 0, 5, [0.3, 0.27, 0.25]);
          b.tube([px + side * 0.2, y + 1.3, z], [px + side * 0.25, y + 1.6, z], 0.04, 0, 4, [0.55, 0.05, 0.05]);
        }
    }
    for (let i = 0; i < 26; i++) {
      const a = b.rand(0, 2 * Math.PI), d = b.rand(8, 70), x = Math.cos(a) * d, z = Math.sin(a) * d;
      if (Math.abs(x) < 26 && z < -25 && z > -85) continue;  // pas dans le château
      deadTree(b, x, z, heightAt(x, z), b.rand(0.9, 1.4), [0.07, 0.05, 0.05]);
    }
    for (let i = 0; i < 40; i++) {  // pics rocheux à l'horizon
      const a = b.rand(0, 2 * Math.PI), d = b.rand(115, 190), x = Math.cos(a) * d, z = Math.sin(a) * d, y = heightAt(x, z);
      b.tube([x, y - 2, z], [x + b.rand(-5, 5), y + b.rand(25, 65), z + b.rand(-5, 5)], b.rand(10, 22), 0, 6, () => b.jit([0.1, 0.07, 0.08], 0.2));
    }
    for (let i = 0; i < 30; i++) {
      const a = b.rand(0, 2 * Math.PI), d = b.rand(5, 60), x = Math.cos(a) * d, z = Math.sin(a) * d;
      rock(b, x, z, heightAt(x, z), b.rand(0.4, 1.4), [0.15, 0.12, 0.12]);
    }
    for (let i = 0; i < 550; i++) {
      const a = b.rand(0, 2 * Math.PI), d = b.rand(3, 45);
      ember(b, Math.cos(a) * d, 0, Math.sin(a) * d - 15);
    }
    // Lumière de face (la lune rouge est derrière le château, la lave éclaire les murs).
    return { data: b.d, fog: [0.2, 0.05, 0.04], fogDensity: 0.009, sun: norm([0.3, 0.6, 0.75]), sunCol: [0.75, 0.32, 0.22], ambient: [0.42, 0.28, 0.3] };
  }

  const themeOf = (level) => (level >= 6 ? 'castle' : level >= 4 ? 'village' + (level >= 5 ? '5' : '4') : 'meadow');
  function build(theme) {
    if (theme === 'castle') return bossCastle();
    if (theme.startsWith('village')) return village(Number(theme.slice(7)));
    return meadow();
  }

  // ---------- WebGL ----------
  let gl = null, prog = null, vao = null, vbo = null, count = 0, scene = null, theme = null, wantedTheme = themeOf(1), U = {};
  function init(context) {
    gl = context;
    const sh = (type, src) => {
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) console.error('world shader', gl.getShaderInfoLog(s));
      return s;
    };
    prog = gl.createProgram();
    gl.attachShader(prog, sh(gl.VERTEX_SHADER, VS));
    gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, FS));
    gl.linkProgram(prog);
    for (const n of ['proj', 'view', 't', 'lift', 'sunDir', 'sunCol', 'ambient', 'fogCol', 'fogDensity']) U[n] = gl.getUniformLocation(prog, n);
    vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    vbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    const stride = 11 * 4;
    [['pos', 3, 0], ['col', 3, 3], ['nrm', 3, 6], ['ex', 2, 9]].forEach(([name, size, off]) => {
      const l = gl.getAttribLocation(prog, name);
      gl.enableVertexAttribArray(l);
      gl.vertexAttribPointer(l, size, gl.FLOAT, false, stride, off * 4);
    });
    gl.bindVertexArray(null);
  }
  function upload() {
    if (theme === wantedTheme && scene) return;
    theme = wantedTheme;
    const t0 = performance.now();
    scene = build(theme);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(scene.data), gl.STATIC_DRAW);
    count = scene.data.length / 11;
    scene.data = null;
    console.log(`monde ${theme} : ${count / 3} triangles en ${Math.round(performance.now() - t0)} ms`);
  }
  // Une fois par image, avant les yeux : construit le monde du niveau s'il a changé.
  function prepare() {
    if (!gl) return;
    upload();
    gl.clearColor(scene.fog[0], scene.fog[1], scene.fog[2], 1);
  }
  // Un œil. `lift` : hauteur à ajouter (repère sans sol connu : le sol est 1,6 m sous les yeux).
  function draw(projection, viewMatrix, timeS, lift) {
    if (!scene) return;
    gl.useProgram(prog);
    gl.bindVertexArray(vao);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.uniformMatrix4fv(U.proj, false, projection);
    gl.uniformMatrix4fv(U.view, false, viewMatrix);
    gl.uniform1f(U.t, timeS);
    gl.uniform1f(U.lift, lift);
    gl.uniform3fv(U.sunDir, scene.sun);
    gl.uniform3fv(U.sunCol, scene.sunCol);
    gl.uniform3fv(U.ambient, scene.ambient);
    gl.uniform3fv(U.fogCol, scene.fog);
    gl.uniform1f(U.fogDensity, scene.fogDensity);
    gl.drawArrays(gl.TRIANGLES, 0, count);
    gl.disable(gl.DEPTH_TEST);
    gl.bindVertexArray(null);
  }
  return {
    init, prepare, draw, themeOf,
    setLevel(level) { wantedTheme = themeOf(level); },
    state: () => ({ theme, wanted: wantedTheme, triangles: count / 3 }),
    _build: build,  // tests hors casque
  };
})();
if (typeof module !== 'undefined') module.exports = World;
