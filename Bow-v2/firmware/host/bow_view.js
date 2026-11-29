/* Orthographic recorder illustration. The incoming quaternion rotates IMU to
 * world, where +Z follows gravity. On the model, +Y runs from frog to tip
 * and +Z from the hair toward the stick. */
(() => {
  'use strict';

  const dot = (a, b) => a.reduce((sum, value, i) => sum + value * b[i], 0);
  const subtract = (a, b) => a.map((value, i) => value - b[i]);
  const lerp = (a, b, t) => a.map((value, i) => value + (b[i] - value) * t);
  const cross = ([ax, ay, az], [bx, by, bz]) =>
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx];
  const unit = v => {
    const length = Math.hypot(...v) || 1;
    return v.map(value => value / length);
  };

  const elevation = 26 * Math.PI / 180;
  // Camera right is world −Y, so the tip points left at the reference heading.
  const right = [0,-1,0];
  const up = [-Math.sin(elevation),0,-Math.cos(elevation)];
  const forward = cross(right, up);
  const light = unit([-0.34, 0.39, -0.85]);
  const resting = [0,0,1,0];  // Hair below stick, with bow +Y preserved.
  // The IMU is at the frog. Its model position is the center of the frog eye.
  const frog = [0,-1.628,.023];

  function matrix([w, x, y, z]) {
    return [
      [1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)],
      [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)],
      [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)],
    ];
  }

  // Stations are [longitudinal position, stick height, radius].
  const stick = [[-1.81,.188,.032], [-1.50,.184,.030], [-1.20,.168,.027],
    [-.95,.132,.024], [-.69,.086,.021], [-.38,.045,.019], [-.03,.023,.017],
    [.32,.027,.015], [.63,.054,.014], [.96,.086,.013], [1.25,.116,.012],
    [1.53,.139,.011], [1.77,.151,.011]];
  const hairHeight = -.105;
  const heel = -1.36, tip = 1.79;

  function makeBow() {
    const pieces = [];
    const face = (points, color, options = {}) => {
      const normal = options.normal || unit(cross(subtract(points[1], points[0]),
        subtract(points[2], points[0])));
      pieces.push({points, color, normal, doubleSided: options.doubleSided});
    };
    const stroke = (points, color, width) =>
      pieces.push({points, color, width});

    function tube(stations, color, sides = 10) {
      const rings = stations.map(([y, z, radius]) => Array.from({length: sides}, (_, i) => {
        const theta = i * 2 * Math.PI / sides;
        return [radius * Math.cos(theta), y, z + radius * Math.sin(theta)];
      }));
      for (let row = 1; row < rings.length; row++) {
        const earlier = rings[row - 1], later = rings[row];
        for (let i = 0; i < sides; i++) {
          const next = (i + 1) % sides;
          face([earlier[i], later[i], later[next], earlier[next]], color);
        }
      }
      face(rings[0], color, {normal: [0,-1,0]});
      face(rings.at(-1), color, {normal: [0,1,0]});
    }

    function solid(profile, halfWidth, color) {
      const area = profile.reduce((sum, [y,z], i) => {
        const [nextY, nextZ] = profile[(i + 1) % profile.length];
        return sum + y * nextZ - z * nextY;
      }, 0);
      const outline = area > 0 ? profile : [...profile].reverse();
      const left = outline.map(([y,z]) => [-halfWidth,y,z]);
      const right = outline.map(([y,z]) => [halfWidth,y,z]);
      face(left, color, {normal: [-1,0,0]});
      face(right, color, {normal: [1,0,0]});
      for (let i = 0; i < left.length; i++) {
        const next = (i + 1) % left.length;
        face([left[i], left[next], right[next], right[i]], color);
      }
    }

    const wood = [166, 83, 41], ebony = [46, 40, 36], leather = [72, 53, 43];
    const nickel = [198, 203, 199], silverShade = [121, 133, 132];
    const pearl = [168, 210, 199], ivory = [224, 211, 177], hair = [194, 174, 125];

    tube(stick, wood);
    tube([[-1.99,.188,.037], [-1.80,.188,.037]], ebony);
    for (const y of [-1.975, -1.84]) {
      tube([[y,.188,.040], [y+.030,.188,.040]], nickel);
    }
    tube([[-1.32,.175,.032], [-1.11,.156,.032]], leather);
    tube([[-1.11,.156,.032], [-.95,.132,.028]], nickel);
    for (let i = 0; i < 6; i++) {
      const fraction = (i + .4) / 6;
      const y = -1.11 + .16 * fraction;
      const z = .156 - .024 * fraction;
      const radius = .0335 - .004 * fraction;
      tube([[y,z,radius], [y+.004,z-.0006,radius]], silverShade);
    }

    solid([[-1.79,.158], [-1.34,.154], [-1.39,.109], [-1.46,.084],
      [-1.48,.046], [-1.46,-.004], [-1.42,-.051], [-1.41,-.128],
      [-1.70,-.128], [-1.77,-.091], [-1.79,-.037]], .060, ebony);
    solid([[-1.436,-.051], [-1.335,-.063], [-1.32,-.124], [-1.429,-.132]],
      .059, nickel);
    solid([[-1.686,-.128], [-1.46,-.128], [-1.46,-.116], [-1.686,-.116]],
      .045, pearl);
    for (const side of [-1, 1]) {
      for (const [radius, x, color] of [[.049,.061,nickel], [.039,.063,pearl]]) {
        const eye = Array.from({length: 14}, (_, i) => {
          const angle = i * 2 * Math.PI / 14;
          return [side*x, frog[1] + radius*Math.cos(angle), frog[2] + radius*Math.sin(angle)];
        });
        face(eye, color, {normal: [side,0,0]});
      }
    }

    solid([[1.69,.130], [1.75,.166], [1.86,.166], [1.92,.142],
      [1.94,.098], [1.90,.052], [1.86,-.032], [1.835,-.108],
      [1.756,-.108], [1.774,-.050], [1.796,.038], [1.768,.098]],
      .028, wood);
    solid([[1.758,-.098], [1.839,-.098], [1.831,-.119], [1.752,-.119]],
      .029, ivory);

    const divisions = 16, strandOffsets = [-.75, 0, .75];
    for (let i = 0; i < divisions; i++) {
      const fraction = i / divisions;
      const y = heel + (tip - heel) * fraction;
      const nextY = y + (tip - heel) / divisions;
      const width = .039 - fraction * .014, nextWidth = width - .014 / divisions;
      face([[-width,y,hairHeight], [width,y,hairHeight], [nextWidth,nextY,hairHeight],
        [-nextWidth,nextY,hairHeight]], hair, {doubleSided:true});
      for (const offset of strandOffsets) {
        stroke([[offset*width,y,hairHeight], [offset*nextWidth,nextY,hairHeight]],
          offset ? [212,194,148] : [235,219,178], offset ? .51 : .88);
      }
    }
    return pieces;
  }

  const bow = makeBow();
  const modelPoints = bow.flatMap(piece => piece.points);
  const frogRadius = Math.max(...modelPoints.map(point => Math.hypot(...subtract(point,frog))));

  class BowView {
    constructor(canvas, {bowLengthMetres = .61} = {}) {
      if (!Number.isFinite(bowLengthMetres) || bowLengthMetres <= 0) {
        throw new RangeError('Expected a positive bow hair length in metres.');
      }
      // Match the measured usable hair span from heel to tip.
      const metresPerModelUnit = bowLengthMetres / (tip - heel);
      const fromFrog = point => subtract(point, frog).map(value => value * metresPerModelUnit);
      this.metricBow = bow.map(piece => ({...piece, points: piece.points.map(fromFrog)}));
      this.metricRadius = frogRadius * metresPerModelUnit;
      this.shadowStick = stick.map(([y,z]) => fromFrog([0,y,z]));
      this.shadowHair = [fromFrog([0,heel,hairHeight]), fromFrog([0,tip,hairHeight])];
      this.canvas = canvas;
      this.context = canvas.getContext('2d');
      this.current = this.from = this.target = resting;
      this.generation = null;
      this.stale = false;
      this.start = -Infinity;
      this.frame = null;
      new ResizeObserver(() => this.schedule()).observe(canvas);
      this.schedule();
    }

    setOrientation({quaternion, stale, generation}) {
      if (this.generation !== null && generation < this.generation) return;
      let next = resting;
      if (quaternion) {
        const [w,x,y,z] = quaternion;
        // The mounted IMU and model face opposite ways about the bow's length.
        next = unit([-y,-z,w,x]);
      }
      const muted = Boolean(quaternion && stale);
      if (this.generation !== generation) {
        this.generation = generation;
        this.current = this.from = this.target = next;
        this.start = -Infinity;
        this.stale = muted;
        this.schedule();
        return;
      }
      if (Math.abs(dot(this.target, next)) < .99999999) {
        this.from = this.current;
        this.target = dot(this.current, next) < 0 ? next.map(v => -v) : next;
        this.start = performance.now();
        this.schedule();
      }
      if (this.stale !== muted) {
        this.stale = muted;
        this.schedule();
      }
    }

    schedule() {
      if (this.frame === null) this.frame = requestAnimationFrame(time => this.draw(time));
    }

    draw(time) {
      this.frame = null;
      const {canvas, context: ctx} = this;
      const w = canvas.clientWidth, h = canvas.clientHeight;
      if (!ctx || w <= 20 || h <= 20) return;
      const ratio = Math.min(window.devicePixelRatio || 1, 3);
      if (canvas.width !== Math.round(w*ratio) || canvas.height !== Math.round(h*ratio)) {
        canvas.width = Math.round(w*ratio);
        canvas.height = Math.round(h*ratio);
      }
      ctx.setTransform(canvas.width/w, 0, 0, canvas.height/h, 0, 0);
      ctx.clearRect(0, 0, w, h);
      const ox = w*.5, oy = h*.5;
      // Fit the full turning radius with a fixed zoom and the frog at the center.
      const scale = (Math.min(ox, oy) - 10) / (this.metricRadius + .1);
      const project = p => [ox + scale*dot(right,p), oy - scale*dot(up,p), dot(forward,p)];
      const path = points => {
        ctx.beginPath();
        ctx.moveTo(points[0][0], points[0][1]);
        for (let i=1; i<points.length; i++) ctx.lineTo(points[i][0], points[i][1]);
      };
      const segment = (a,b) => { path([a,b]); ctx.stroke(); };
      const floor = .74, limit = .5;
      ctx.strokeStyle = '#dfe9e4';
      ctx.lineWidth = 1;
      for (let i=-5; i<=5; i++) {
        segment(project([i*.1,-limit,floor]),project([i*.1,limit,floor]));
        segment(project([-limit,i*.1,floor]),project([limit,i*.1,floor]));
      }

      const t = Math.max(0, Math.min(1,(time-this.start)/52));
      this.current = t === 1 ? this.target : unit(lerp(this.from, this.target, t));
      const rotation = matrix(this.current);
      const rotate = p => rotation.map(axis => dot(axis,p));

      ctx.strokeStyle = '#9cb7ac';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(ox, oy, 4.5, 0, 2 * Math.PI);
      ctx.stroke();

      ctx.strokeStyle = 'rgba(51, 82, 69, .095)';
      ctx.lineCap = ctx.lineJoin = 'round';
      const shadow = p => {
        const [x,y] = rotate(p);
        return project([x,y,floor]);
      };
      ctx.lineWidth = scale*.01;
      path(this.shadowStick.map(shadow));
      ctx.stroke();
      ctx.lineWidth = scale*.014;
      segment(...this.shadowHair.map(shadow));

      const visible = [];
      for (const piece of this.metricBow) {
        const normal = piece.normal ? rotate(piece.normal) : null;
        if (normal && !piece.doubleSided && dot(normal,forward) <= 0) continue;
        const points = piece.points.map(p => project(rotate(p)));
        const depth = points.reduce((sum,p) => sum+p[2], 0)/points.length;
        visible.push({piece, points, depth, normal});
      }
      visible.sort((a,b) => a.depth - b.depth);
      ctx.lineJoin = ctx.lineCap = 'round';
      ctx.globalAlpha = this.stale ? .42 : 1;
      for (const {piece, points, normal} of visible) {
        const shade = normal ? .74 + .27*Math.max(0,dot(normal,light)) : 1;
        const color = 'rgb(' + piece.color.map(channel => Math.round(channel*shade)).join(',') + ')';
        path(points);
        ctx.strokeStyle = color;
        if (piece.width) {
          ctx.lineWidth = piece.width;
        } else {
          ctx.closePath();
          ctx.fillStyle = color;
          ctx.fill();
          ctx.lineWidth = .65;  // Seal subpixel gaps between neighboring faces.
        }
        ctx.stroke();
      }
      ctx.globalAlpha = 1;

      // Keep the world gravity marker above the moving scene.
      const gx = Math.max(34, w*.2), gy = h*.3;
      ctx.strokeStyle = '#568778';
      ctx.fillStyle = '#426f61';
      ctx.lineWidth = 1.45;
      segment([gx,gy-28],[gx,gy+24]);
      segment([gx-4,gy+17],[gx,gy+24]);
      segment([gx+4,gy+17],[gx,gy+24]);
      ctx.textAlign = 'center';
      ctx.font = '600 11px system-ui, sans-serif';
      ctx.fillText('−Z', gx, gy-36);
      ctx.font = '11px system-ui, sans-serif';
      ctx.fillText('Gravity +Z',gx,gy+42);

      const maxBarLength = Math.min(w*.22, 84) / scale;
      const base = 10 ** Math.floor(Math.log10(maxBarLength));
      const barLength = (maxBarLength >= 5*base ? 5 : maxBarLength >= 2*base ? 2 : 1) * base;
      const end = w - 18, begin = end - barLength*scale, bottom = h - 18;
      ctx.lineWidth = 1;
      segment([begin,bottom],[end,bottom]);
      segment([begin,bottom-3],[begin,bottom+3]);
      segment([end,bottom-3],[end,bottom+3]);
      const barLabel = barLength < 1 ? `${+((barLength*100).toPrecision(2))} cm` : `${barLength} m`;
      ctx.fillText(barLabel, (begin + end)*.5, bottom - 7);

      if (t < 1) this.schedule();
    }
  }

  window.BowView = BowView;
})();
