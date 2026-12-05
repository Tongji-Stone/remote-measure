const TAU = Math.PI * 2;
const RAD = Math.PI / 180;
const clamp = (value, low, high) => Math.min(high, Math.max(low, value));
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => a.map((value, i) => value - b[i]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const rgb = (color, light) => "rgb(" + color.map(component => Math.round(clamp(component * light, 0, 255))).join(",") + ")";
const palette = {
  black: [33, 48, 67], slate: [60, 81, 105], edge: [107, 128, 151],
  steel: [147, 168, 188], white: [184, 206, 220],
  mint: [90, 233, 192], amber: [249, 174, 101], darkAmber: [171, 108, 64],
};

function spin(point, angle) {
  const [x, y, z] = point;
  const c = Math.cos(angle), s = Math.sin(angle);
  return [x * c + z * s, y, z * c - x * s];
}

export function mountModel(canvas) {
  const ctx = canvas.getContext("2d");
  const rest = {azimuth: 0.64, elevation: 0.58, distance: 7.6};
  const view = {...rest};
  const cameraTarget = [0, 0.58, 0];
  let pose = {yaw: 0, pitch: 100};
  const goal = {...pose};
  const reduceMotion = matchMedia("(prefers-reduced-motion: reduce)");
  let frame = 0;
  let previousTime = 0;
  let drag = null;

  function invalidate() {
    if (!frame) frame = requestAnimationFrame(draw);
  }

  function draw(now) {
    frame = 0;
    const delta = previousTime ? Math.min(now - previousTime, 40) : 16;
    previousTime = now;
    for (const key of ["yaw", "pitch"]) {
      const difference = goal[key] - pose[key];
      pose[key] = reduceMotion.matches || Math.abs(difference) < .025
        ? goal[key] : pose[key] + difference * (1 - Math.exp(-delta / 105));
    }
    if (pose.yaw !== goal.yaw || pose.pitch !== goal.pitch) invalidate();

    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width || !height) return;
    const dpi = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(width * dpi) || canvas.height !== Math.round(height * dpi)) {
      canvas.width = Math.round(width * dpi);
      canvas.height = Math.round(height * dpi);
    }
    ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
    ctx.clearRect(0, 0, width, height);

    const sa = Math.sin(view.azimuth), ca = Math.cos(view.azimuth);
    const se = Math.sin(view.elevation), ce = Math.cos(view.elevation);
    const right = [ca, 0, -sa], up = [-se * sa, ce, -se * ca], sight = [sa * ce, se, ca * ce];
    const focus = Math.min(width * 1.45, height * 1.76);
    function project(point) {
      const rel = sub(point, cameraTarget);
      const depth = view.distance - dot(rel, sight);
      return [
        width * .5 + dot(rel, right) * focus / depth,
        height * .44 - dot(rel, up) * focus / depth,
        depth,
      ];
    }

    function line(points, color, weight = 1) {
      ctx.beginPath();
      points.map(project).forEach(([x, y], index) => index ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
      ctx.lineWidth = weight;
      ctx.strokeStyle = color;
      ctx.stroke();
    }
    function ring(radius, y, start = 0, arc = TAU, count = 72) {
      return Array.from({length: count + 1}, (_, index) => {
        const angle = start + arc * index / count;
        return [radius * Math.cos(angle), y, radius * Math.sin(angle)];
      });
    }

    for (let index = -6; index <= 6; ++index) {
      const x = index / 1.5;
      const color = index === 0 ? "#6b8aab35" : "#52709129";
      line([[x, -.035, -4], [x, -.035, 4]], color);
      line([[-4, -.035, x], [4, -.035, x]], color);
    }
    const [sx, sy] = project([0, -.015, 0]);
    const shadow = ctx.createRadialGradient(sx, sy, 1, sx, sy, Math.min(width, height) * .38);
    shadow.addColorStop(0, "#050a13b8");
    shadow.addColorStop(1, "#050a1300");
    ctx.fillStyle = shadow;
    ctx.fillRect(0, 0, width, height);
    line(ring(2.03, .015), "#59809a77");
    line(ring(2.16, .015), "#66d8bc4a");
    for (let i = 0; i < 36; ++i) {
      const a = TAU * i / 36;
      const r = i % 3 === 0 ? 1.94 : 1.99;
      line([[Math.cos(a) * r, .015, Math.sin(a) * r], [Math.cos(a) * 2.03, .015, Math.sin(a) * 2.03]], "#73a1b580");
    }
    const yaw = pose.yaw * RAD;
    line(ring(2.16, .02, Math.PI / 2 - yaw - .22, .44, 18), "#69e6c8", 2);

    const faces = [];
    const identity = point => point;
    const deck = point => spin(point, yaw);
    const pivot = [0, .706, .116];
    const shaft = ([x, y, z]) => deck([y, pivot[1] - x, pivot[2] + z]);
    const tilt = ([x, y, z]) => {
      const angle = (100 - pose.pitch) * RAD;
      return deck([x, pivot[1] + y * Math.cos(angle) - z * Math.sin(angle),
        pivot[2] + y * Math.sin(angle) + z * Math.cos(angle)]);
    };
    function face(vertices, color, transform, edge = true) {
      const geometry = vertices.map(transform);
      const normal = cross(sub(geometry[1], geometry[0]), sub(geometry[2], geometry[0]));
      const area = Math.hypot(...normal);
      if (area < .000001) return;
      const unit = normal.map(value => value / area);
      if (dot(unit, sight) < -.14) return;
      const projected = geometry.map(project);
      const depth = projected.reduce((sum, point) => sum + point[2], 0) / projected.length;
      const light = .72 + Math.max(0, dot(unit, [-.33, .8, .48])) * .35;
      faces.push({projected, depth, fill: rgb(color, light), edge});
    }
    function box(center, size, color, transform = identity) {
      const [x, y, z] = center;
      const [a, b, c] = size.map(value => value / 2);
      const corners = [
        [x-a,y-b,z-c], [x+a,y-b,z-c], [x+a,y+b,z-c], [x-a,y+b,z-c],
        [x-a,y-b,z+c], [x+a,y-b,z+c], [x+a,y+b,z+c], [x-a,y+b,z+c],
      ];
      for (const order of [[0,3,2,1],[4,5,6,7],[0,4,7,3],[1,2,6,5],[3,7,6,2],[0,1,5,4]]) {
        face(order.map(index => corners[index]), color, transform);
      }
    }
    function cylinder(center, radius, size, body, lid, transform = identity, sides = 36) {
      const [x, y, z] = center;
      const row = level => Array.from({length: sides}, (_, index) => {
        const a = TAU * index / sides;
        return [x + radius * Math.cos(a), level, z + radius * Math.sin(a)];
      });
      const bottom = row(y - size / 2), top = row(y + size / 2);
      face(bottom, body, transform, false);
      for (let i = 0; i < sides; ++i) {
        const next = (i + 1) % sides;
        face([bottom[i], top[i], top[next], bottom[next]], body, transform, false);
      }
      face([...top].reverse(), lid, transform, false);
    }

    for (const x of [-.93, .93]) for (const z of [-.87, .87]) {
      box([x, .07, z], [.42, .13, .44], palette.black);
    }
    cylinder([0,.20,0], 1.59, .24, palette.black, palette.slate);
    cylinder([0,.326,0], 1.575, .048, palette.edge, palette.steel);
    cylinder([0,.389,0], 1.45, .110, palette.slate, palette.edge, deck);
    cylinder([0,.457,0], 1.42, .052, palette.black, palette.steel, deck);
    for (const a of [45, 135, 225, 315]) {
      cylinder([1.15 * Math.cos(a * RAD),.489,1.15 * Math.sin(a * RAD)], .066, .024, palette.slate, palette.white, deck, 12);
    }
    box([0,.488,1.289], [.30,.028,.14], palette.mint, deck);
    // The servo body sits on the platter. The orange horn rotates around its low, exposed shaft.
    box([-.035,.499,-.098], [.95,.028,.72], palette.edge, deck);
    box([-.03,.627,-.085], [.79,.242,.63], palette.black, deck);
    box([-.03,.756,-.085], [.77,.022,.61], palette.slate, deck);
    box([-.03,.635,.241], [.55,.122,.021], palette.darkAmber, deck);
    for (const x of [-.323, .255]) {
      cylinder([x,.772,-.27], .029, .016, palette.black, palette.white, deck, 12);
    }
    cylinder([0,.386,0], .143, .11, palette.slate, palette.edge, shaft, 22);
    cylinder([0,.459,0], .113, .051, palette.darkAmber, palette.amber, shaft, 22);
    box([.497,0,.109], [.049,.090,.174], palette.amber, tilt);
    box([.522,0,.178], [.021,.063,.050], palette.white, tilt);
    cylinder([0,.535,0], .039, .024, palette.edge, palette.white, shaft, 16);

    const axisSide = ([x, y, z]) => deck([.59 + y, pivot[1] + x, pivot[2] + z]);
    for (const faceData of faces.sort((a, b) => b.depth - a.depth)) {
      ctx.beginPath();
      faceData.projected.forEach(([x, y], index) => index ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
      ctx.closePath();
      ctx.fillStyle = faceData.fill;
      ctx.fill();
      ctx.lineWidth = faceData.edge ? .75 : .48;
      ctx.strokeStyle = faceData.edge ? "#101b27a9" : faceData.fill;
      ctx.stroke();
    }
    if (dot(sub(axisSide([0, .1, 0]), axisSide([0, 0, 0])), sight) > 0) {
      const arc = ring(.25, 0, -.9, 2.18, 28).map(axisSide);
      line(arc, "#ffbc7db7", 1.35);
    }
  }

  canvas.addEventListener("pointerdown", event => {
    if (event.button !== 0) return;
    drag = [event.clientX, event.clientY];
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener("pointermove", event => {
    if (!drag) return;
    view.azimuth += (drag[0] - event.clientX) * .009;
    view.elevation = clamp(view.elevation + (event.clientY - drag[1]) * .007, .15, 1.38);
    drag = [event.clientX, event.clientY];
    invalidate();
  });
  for (const event of ["pointerup", "pointercancel", "lostpointercapture"]) {
    canvas.addEventListener(event, () => { drag = null; });
  }
  canvas.addEventListener("wheel", event => {
    event.preventDefault();
    view.distance = clamp(view.distance + Math.sign(event.deltaY) * .44, 5.2, 11.5);
    invalidate();
  }, {passive: false});
  const observer = new ResizeObserver(invalidate);
  observer.observe(canvas);
  invalidate();
  return {
    aim(yaw, pitch) {
      if (Number.isFinite(yaw)) goal.yaw = yaw;
      if (Number.isFinite(pitch)) goal.pitch = pitch;
      invalidate();
    },
    reset() {
      Object.assign(view, rest);
      invalidate();
    },
  };
}
