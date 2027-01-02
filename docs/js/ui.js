// Shared page builder of the viewers. A page describes its state, computation and drawings; UI.page does the rest.
"use strict";

const UI = (() => {
  const T = (str, ...args) => (typeof I18N !== "undefined" ? I18N.t(str, ...args) : str.replace(/\{(\d+)\}/g, (_, i) => args[Number(i)] ?? `{${i}}`));
  const COLOR = { ink: "#111827", muted: "#4b5563", grid: "#e5e7eb", light: "#d1d5db", gray: "#6b7280", blue: "#2563eb",
    orange: "#ea580c", red: "#dc2626", green: "#059669", purple: "#9333ea" };
  const REPO = "https://github.com/j0hoon/autonomous-driving-lab/blob/main";
  const clip = (value, low, high) => Math.min(Math.max(value, low), high);
  const deg = (angle) => (angle * 180) / Math.PI;
  const rad = (angle) => (angle * Math.PI) / 180;
  const range = (count, f = (i) => i) => Array.from({ length: count }, (_, i) => f(i));
  const faded = (color, alpha) => `rgba(${[1, 3, 5].map((i) => parseInt(color.slice(i, i + 2), 16)).join(", ")}, ${alpha})`;

  /** Typeset negative numbers with a real minus sign and drop the sign of zero. */
  const tidy = (html) => html.replace(/(^|[^\w.])-(?=\d)/g, "$1−").replace(/−(0(?:\.0+)?)(?![\d.])/g, "$1");

  function ticks(low, high, count) {
    const raw = (high - low) / count;
    const power = 10 ** Math.floor(Math.log10(raw));
    const size = power * [1, 2, 5, 10].find((m) => m * power >= raw * (1 - 1e-9));
    const first = Math.ceil(low / size - 1e-9);
    return range(Math.floor(high / size + 1e-9) - first + 1, (i) => (first + i) * size);
  }

  // ---- canvas ----------------------------------------------------------------

  function makePen(ctx) {
    const trace = (points) => {
      ctx.beginPath();
      points.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
    };
    return {
      line(points, color, width = 2, dash = []) {
        trace(points);
        Object.assign(ctx, { strokeStyle: color, lineWidth: width, lineJoin: "round" });
        ctx.setLineDash(dash);
        ctx.stroke();
        ctx.setLineDash([]);
      },
      fill(points, color) {
        trace(points);
        ctx.fillStyle = color;
        ctx.fill();
      },
      dot([x, y], radius, color, ring = true) {
        ctx.beginPath();
        ctx.arc(x, y, radius, 0, 2 * Math.PI);
        Object.assign(ctx, { fillStyle: color, strokeStyle: "#fff", lineWidth: 2 });
        ctx.fill();
        if (ring) ctx.stroke();
      },
      text(string, [x, y], align = "left", color = COLOR.ink) {
        Object.assign(ctx, { fillStyle: color, textAlign: align });
        ctx.fillText(string, x, y);
      },
    };
  }

  /** Drawing tools in data coordinates on top of a pixel mapping X, Y. */
  function makeMap(c, X, Y, inverse, scale, box) {
    const px = ([x, y]) => [X(x), Y(y)];
    const map = {
      X, Y, inverse, scale, box,
      line: (points, ...style) => c.pen.line(points.map(px), ...style),
      fill: (points, color) => c.pen.fill(points.map(px), color),
      dot: (point, ...style) => c.pen.dot(px(point), ...style),
      text: (string, point, align, color, shift = [0, 0]) => c.pen.text(string, [X(point[0]) + shift[0], Y(point[1]) + shift[1]], align, color),
      rect: (x0, y0, x1, y1, color) => map.fill([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], color),
      circle: (point, radius, color) => map.fill(range(40, (i) => [point[0] + radius * Math.cos((i * Math.PI) / 20), point[1] + radius * Math.sin((i * Math.PI) / 20)]), color),
      cross: (point, size, color) => {
        const [x, y] = px(point);
        c.pen.line([[x - size, y - size], [x + size, y + size]], color, 2);
        c.pen.line([[x - size, y + size], [x + size, y - size]], color, 2);
      },
      triangle: (point, color) => {
        const [x, y] = px(point);
        c.pen.fill([[x, y - 9], [x + 8, y + 6], [x - 8, y + 6]], color);
      },
      /** Ellipse that holds sigmas standard deviations of a 2x2 covariance. */
      ellipse(mean, cov, sigmas, color) {
        const a = Math.sqrt(Math.max(cov[0][0], 1e-12));
        const b = cov[0][1] / a;
        const d = Math.sqrt(Math.max(cov[1][1] - b * b, 0));
        const points = range(49, (i) => {
          const [u, w] = [Math.cos((i * Math.PI) / 24), Math.sin((i * Math.PI) / 24)];
          return [mean[0] + sigmas * a * u, mean[1] + sigmas * (b * u + d * w)];
        });
        map.fill(points, faded(color, 0.12));
        map.line(points, color, 2);
      },
      car({ x, y, yaw, steer = 0 }, color = COLOR.blue, wheelbase = 2.7) {
        const { ctx } = c;
        const size = Math.max(scale, 4);
        ctx.save();
        ctx.translate(X(x), Y(y));
        ctx.rotate(-yaw);
        ctx.beginPath();
        ctx.roundRect(-0.9 * size, -0.9 * size, (wheelbase + 1.8) * size, 1.8 * size, 0.3 * size);
        Object.assign(ctx, { fillStyle: faded(color, 0.18), strokeStyle: color, lineWidth: 2 });
        ctx.fill();
        ctx.stroke();
        for (const [along, angle] of [[0, 0], [wheelbase, steer]]) {
          for (const side of [-0.72, 0.72]) {
            ctx.save();
            ctx.translate(along * size, side * size);
            ctx.rotate(-angle);
            ctx.fillStyle = COLOR.ink;
            ctx.fillRect(-0.35 * size, -0.12 * size, 0.7 * size, 0.24 * size);
            ctx.restore();
          }
        }
        ctx.restore();
      },
      ruler(metres) {
        const [x, y] = [c.width - 16, c.height - 14];
        c.pen.line([[x - metres * scale, y], [x, y]], COLOR.ink, 2);
        c.pen.text(`${metres} m`, [x, y - 6], "right");
      },
    };
    return map;
  }

  function prepare(canvas) {
    const ratio = window.devicePixelRatio || 1;
    const width = canvas.clientWidth;
    // A map (data-ratio) gets shorter on narrow screens instead of leaving blank space.
    const height = Math.min(Number(canvas.dataset.height), width * Number(canvas.dataset.ratio || Infinity));
    canvas.style.height = `${height}px`;
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.font = '12px "Noto Sans KR", "Noto Sans SC", "Noto Sans JP", "Malgun Gothic", system-ui, sans-serif';
    const c = { ctx, width, height, pen: makePen(ctx) };
    /** Equal-aspect view that shows at least the given ranges. */
    c.view = ([x0, x1], [y0, y1], pad = 10) => {
      const scale = Math.min((width - 2 * pad) / (x1 - x0), (height - 2 * pad) / (y1 - y0));
      const [cx, cy] = [(x0 + x1) / 2, (y0 + y1) / 2];
      return makeMap(c, (x) => width / 2 + (x - cx) * scale, (y) => height / 2 - (y - cy) * scale,
        (px, py) => [cx + (px - width / 2) / scale, cy - (py - height / 2) / scale], scale, null);
    };
    /** Plot with axes. log draws the y axis in powers of ten. */
    c.axes = ({ x: [x0, x1], y: [low, high], xLabel, yLabel, log = false, xTicks, yTicks }) => {
      const f = log ? Math.log10 : (v) => v;
      const [y0, y1] = [f(low), f(high)];
      const box = { left: 50, right: width - 18, top: 22, bottom: height - 36 };
      const X = (x) => box.left + ((x - x0) / (x1 - x0)) * (box.right - box.left);
      const Y = (y) => box.bottom - ((log ? f(Math.max(y, low)) : y) - y0) / (y1 - y0) * (box.bottom - box.top);
      const inverse = (px, py) => {
        const y = y0 + ((box.bottom - py) / (box.bottom - box.top)) * (y1 - y0);
        return [x0 + ((px - box.left) / (box.right - box.left)) * (x1 - x0), log ? 10 ** y : y];
      };
      for (const x of xTicks || ticks(x0, x1, Math.max(3, Math.round(width / 90)))) {
        c.pen.line([[X(x), box.top], [X(x), box.bottom]], COLOR.grid, 1);
        c.pen.text(String(Number(x.toPrecision(6))), [X(x), box.bottom + 15], "center", COLOR.muted);
      }
      const powers = ticks(Math.ceil(y0 - 1e-9), Math.floor(y1 + 1e-9), 6).filter(Number.isInteger).map((p) => 10 ** p);
      for (const y of yTicks || (log ? powers : ticks(y0, y1, 5))) {
        c.pen.line([[box.left, Y(y)], [box.right, Y(y)]], COLOR.grid, 1);
        const label = log && (y < 1e-3 || y > 1e4) ? y.toExponential(0) : String(Number(y.toPrecision(6)));
        c.pen.text(label, [box.left - 6, Y(y) + 4], "right", COLOR.muted);
      }
      c.pen.text(yLabel, [4, 12], "left", COLOR.muted);
      c.pen.text(xLabel, [box.right, height - 4], "right", COLOR.muted);
      const map = makeMap(c, X, Y, inverse, 1, box);
      /** Keep curves that leave the y range inside the plot area. */
      map.inside = (draw) => {
        ctx.save();
        ctx.beginPath();
        ctx.rect(box.left, box.top - 2, box.right - box.left, box.bottom - box.top + 4);
        ctx.clip();
        draw();
        ctx.restore();
      };
      return map;
    };
    return c;
  }

  // ---- page --------------------------------------------------------------------

  const make = (tag, attributes = {}, ...children) => {
    const node = document.createElement(tag);
    for (const [name, value] of Object.entries(attributes)) {
      if (name === "html") node.innerHTML = value;
      else if (name.startsWith("on")) node.addEventListener(name.slice(2), value);
      else if (value !== false && value !== undefined) node.setAttribute(name, value);
    }
    node.append(...children);
    return node;
  };

  /** keys: [[shape, color, label], ...] with shape line, dash, dot or area. */
  const legend = (keys = []) => make("div", { class: "keys" }, ...keys.map(([shape, color, label]) => {
    const fill = shape === "dot" || shape === "area" ? "background" : "border-color";
    return make("span", { class: "key" }, make("i", { class: shape, style: `${fill}:${COLOR[color] || color}` }), label);
  }));

  /** Full names of the abbreviations on the page, and of the named methods in its title. */
  function spellOut(title, text) {
    const dict = typeof I18N !== "undefined" ? I18N.names() : NAMES;
    const at = (key, where) => {
      const hit = where.match(new RegExp(`(?<![A-Za-z])${key.replace("*", "\\*")}(?![A-Za-z])`));
      return hit ? hit.index : -1;
    };
    const found = Object.keys(dict).filter((key) => at(key, /^[A-Z]+[a-z]?[A-Z]+\d?$/.test(key) ? text : title) >= 0);
    const shown = found.filter((key) => !found.some((other) => other !== key && other.includes(key) && at(key, title.replace(other, "")) < 0 && !/^[A-Z]+$/.test(key)));
    return shown.sort((a, b) => at(a, text) - at(b, text)).map((key) => `<span><b>${key}</b> ${dict[key]}</span>`).join("");
  }

  function page(config) {
    const state = { ...config.state };
    for (const [key, value] of new URLSearchParams(location.search)) {
      if (key in state) state[key] = typeof state[key] === "number" && Number.isFinite(Number(value)) ? Number(value) : typeof state[key] === "string" ? value : state[key];
    }
    const sliders = config.sliders || [];
    for (const { key, min, max } of sliders) state[key] = clip(state[key], min, max);
    for (const { key, options } of config.choices || []) if (!options.some(([value]) => value === state[key])) state[key] = config.state[key];
    const time = config.time;
    const v = { s: state, d: null, t: 0, seed: 1, now: null, hover: null };
    let playing = false;
    const [syncs, canvases] = [[], []];

    // ---- drawing and computing ----

    const end = () => v.d.end;
    const paint = (only) => {
      if (config.at) v.now = config.at(v);
      for (const item of canvases) {
        if (only && item !== only) continue;
        const c = prepare(item.node);
        item.map = item.draw(c, v) || null;
        if (item.note) item.noteNode.innerHTML = typeof item.note === "function" ? item.note(v) : item.note;
      }
      if (only) return;
      if (time) {
        timeline.value = v.t;
        clock.textContent = `${v.t.toFixed(time.digits ?? 2)} ${time.unit ?? "s"}`;
      }
      if (equation) equation.replaceChildren(...config.equation(v).map((html) => make("p", { class: "equation", html: tidy(html) })));
      if (config.live) showStats();
    };
    const showStats = () => config.stats.forEach((stat, i) => {
      if (typeof stat.label === "function") labelNodes[i].innerHTML = stat.label(v);
      const [value, note, color] = stat.value(v);
      const [valueNode, noteNode] = statNodes[i];
      valueNode.textContent = value;
      valueNode.style.color = color ? COLOR[color] : "";
      noteNode.textContent = note || "";
    });
    const compute = (keepTime) => {
      v.d = config.compute(state, v.seed);
      if (time) {
        v.t = keepTime ? Math.min(v.t, end()) : 0;
        Object.assign(timeline, { max: end(), step: time.step });
      }
      syncs.forEach((sync) => sync());
      paint();
      showStats();
      main.removeAttribute("aria-busy");
    };
    let pending = 0;
    const update = ({ keepTime = true, now = false } = {}) => {
      syncs.forEach((sync) => sync());
      clearTimeout(pending);
      if (now) {
        compute(keepTime);
        return;
      }
      if (config.slow) main.setAttribute("aria-busy", "true");
      pending = setTimeout(() => compute(keepTime), config.slow ? 120 : 0);
    };

    // ---- playback ----

    const play = (on) => {
      playing = on;
      playButton.textContent = on ? T("멈춤") : T("재생");
      if (!on) return;
      if (v.t >= end()) v.t = 0;
      let before = performance.now();
      requestAnimationFrame(function tick(nowTime) {
        if (!playing) return;
        const speed = typeof time.speed === "function" ? time.speed(v) : time.speed ?? 1;
        v.t += clip(nowTime - before, 0, 100) / 1000 * speed;
        before = nowTime;
        if (v.t >= end()) {
          v.t = end();
          play(false);
        }
        paint();
        if (playing) requestAnimationFrame(tick);
      });
    };
    const seek = (t) => {
      if (playing) play(false);
      v.t = clip(t, 0, end());
      paint();
    };
    const api = { update, seek, play };

    // ---- building blocks ----

    function addCanvas(spec, label) {
      const node = make("canvas", { "data-height": spec.height || 240, "data-ratio": spec.ratio, role: "img", "aria-label": spec.aria || label });
      const item = { node, draw: spec.draw, note: spec.note, noteNode: make("p", { class: "note" }) };
      canvases.push(item);
      const point = (event) => item.map && item.map.inverse(event.offsetX, event.offsetY);
      if (spec.hover) {
        node.addEventListener("pointermove", (event) => {
          v.hover = { plot: spec, at: point(event) };
          paint(item);
        });
        node.addEventListener("pointerleave", () => {
          v.hover = null;
          paint(item);
        });
      }
      if (spec.click) node.addEventListener("click", (event) => point(event) && spec.click(v, point(event), api));
      if (spec.handles || spec.paint) {
        let held = null;
        node.style.touchAction = "none";
        node.style.cursor = "grab";
        node.tabIndex = 0;
        const nearest = (event) => {
          const gaps = spec.handles(v).map((h) => Math.hypot(item.map.X(h.at[0]) - event.offsetX, item.map.Y(h.at[1]) - event.offsetY));
          const best = gaps.indexOf(Math.min(...gaps));
          return gaps[best] < (spec.reach || 32) ? best : -1;
        };
        const move = (event, first) => {
          const at = point(event);
          if (held.handle >= 0) spec.handles(v)[held.handle].move(at);
          else spec.paint(v, at, held, first);
          update({ keepTime: !time || !config.restartOnDrag });
        };
        node.addEventListener("pointerdown", (event) => {
          const handle = spec.handles ? nearest(event) : -1;
          if (handle < 0 && !spec.paint) return;
          held = { handle };
          node.setPointerCapture(event.pointerId);
          move(event, true);
        });
        node.addEventListener("pointermove", (event) => held && move(event, false));
        for (const name of ["pointerup", "pointercancel"]) node.addEventListener(name, () => { held = null; });
        node.addEventListener("keydown", (event) => {
          const step = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[event.key];
          if (!step || !spec.handles) return;
          event.preventDefault();
          const handles = spec.handles(v);
          const handle = handles[Math.min(Number(node.dataset.handle || 0), handles.length - 1)];
          handle.move(handle.at.map((value, i) => value + step[i] * (spec.nudge || 0.5)));
          update({ keepTime: !time || !config.restartOnDrag });
        });
      }
      return item;
    }
    const button = (label, onclick, attributes = {}) => make("button", { type: "button", onclick, ...attributes }, label);

    const choices = (config.choices || []).map(({ key, label, options, keep }) => {
      const buttons = options.map(([value, name]) => button(name, () => {
        state[key] = value;
        if (config.onChoice) config.onChoice(state, key);
        update({ keepTime: Boolean(keep) });
      }));
      syncs.push(() => buttons.forEach((node, i) => node.setAttribute("aria-pressed", String(options[i][0] === state[key]))));
      return make("div", { class: "row", role: "group", "aria-label": label }, make("span", { class: "note" }, label), ...buttons);
    });

    const controls = make("div", { class: "controls" }, ...sliders.map(({ key, label, min, max, step, unit = "", digits = 1, show, hidden, reset }) => {
      const output = make("output");
      const input = make("input", { type: "range", min, max, step, "data-key": key });
      input.addEventListener("input", () => {
        state[key] = Number(input.value);
        update({ keepTime: !reset });
      });
      const node = make("label", {}, make("span", { html: label }), output, input);
      syncs.push(() => {
        input.value = state[key];
        output.textContent = show ? show(state[key], v) : `${state[key].toFixed(digits)} ${unit}`;
        node.hidden = Boolean(hidden && hidden(state));
      });
      return node;
    }));

    const playButton = button(T("재생"), () => play(!playing), { class: "main" });
    const timeline = make("input", { class: "timeline", type: "range", min: 0, value: 0, "aria-label": T("시간") });
    timeline.addEventListener("input", () => seek(Number(timeline.value)));
    const clock = make("span", { class: "clock" });
    const transport = time && make("div", { class: "row", style: "margin-top:10px" }, playButton,
      button(T("한 걸음"), () => seek((Math.floor(v.t / time.step + 1e-6) + 1) * time.step)), button(T("처음으로"), () => seek(0)), timeline, clock);
    const extras = make("div", { class: "row", style: "margin-top:10px" }, ...(config.buttons || []).map(({ label, run }) => button(label, () => {
      run(state, v);
      update({ keepTime: false });
    })), ...(config.random ? [button(T("새 잡음으로 다시"), () => {
      v.seed += 1;
      update({ keepTime: false });
    })] : []));

    const scene = addCanvas(config.scene, config.title);
    const statNodes = config.stats.map(() => [make("b"), make("span")]);
    const labelNodes = config.stats.map(({ label }) => make("span", { html: label }));
    const plots = (config.plots || []).map((plot) => {
      const item = addCanvas(plot, plot.title);
      return make("section", { class: "card" }, make("h2", { html: plot.title }), item.node, legend(plot.keys), ...(plot.note ? [item.noteNode] : []));
    });
    const equation = config.equation && make("div");
    const tries = (config.tries || []).flatMap(({ text, set, answer }, i) => [
      make("p", {}, `${i + 1}. ${text} `, button(T("이 조건으로 시작"), () => {
        if (time) play(false);
        Object.assign(state, structuredClone(config.state), set);
        update({ keepTime: false, now: true });
        scene.node.scrollIntoView({ block: "center" });
        if (time) play(true);
      }, { "data-try": i })),
      make("details", {}, make("summary", {}, T("무엇을 볼까")), make("p", { html: answer })),
    ]);

    const readme = typeof I18N !== "undefined" ? I18N.readmeName() : "README.md";
    const homeHref = typeof I18N !== "undefined" ? I18N.link("../index.html") : "../index.html";
    const names = make("p", { class: "note names" });
    const main = make("main", {},
      ...(typeof I18N !== "undefined" ? [I18N.bar()] : []),
      make("p", { class: "note", html: `<a href="${homeHref}">${T("뷰어 목록")}</a> · ${[config.doc].flat().map((d, i, all) => `<a href="${REPO}/${d}/${readme}">${T("수식과 실험 문서")}${all.length > 1 ? ` ${d.split("_").pop().toUpperCase()}` : ""}</a>`).join(" · ")}` }),
      make("h1", {}, config.title), make("p", { class: "lead", html: config.lead }), names,
      make("section", { class: "card", "aria-label": T("조작 화면") }, ...choices, scene.node, legend(config.scene.keys), ...(config.scene.note ? [scene.noteNode] : []),
        ...(transport ? [transport] : []), ...(sliders.length ? [controls] : []), ...(extras.children.length ? [extras] : [])),
      make("div", { class: "stats", "aria-live": config.live ? "off" : "polite" }, ...statNodes.map((nodes, i) =>
        make("div", { class: "stat" }, labelNodes[i], ...nodes))),
      make("div", { class: "grid" }, ...plots),
      ...(equation ? [make("section", { class: "card" }, make("h2", {}, config.equationTitle || T("지금 이 순간의 계산")), equation,
        ...(config.equationNote ? [make("p", { class: "note", html: config.equationNote })] : []))] : []),
      ...(tries.length ? [make("section", { class: "card" }, make("h2", {}, T("해 보기")), ...tries)] : []),
      make("p", { class: "note", html: T('계산은 모두 브라우저에서 한다. Python 코드를 JavaScript로 옮겼고, 결과가 같은지 <a href="{0}/tests">자동으로 검사</a>한다. {1}', REPO, config.footnote || "") }));
    document.body.append(main);
    document.title = `${config.title} | Autonomous Driving Lab`;

    compute(false);
    names.innerHTML = spellOut(config.title, main.textContent);
    new ResizeObserver(() => paint()).observe(scene.node);
    if (time && !window.matchMedia("(prefers-reduced-motion: reduce)").matches) play(true);
    UI.viewer = Object.assign(v, api);
    return UI.viewer;
  }

  /**
   * Plot of values over time that follows the playback, shows values under the pointer and seeks on click.
   * series(v) returns [{ x, y, color, name, dash }]; y may hold NaN.
   */
  function timePlot({ title, yLabel, xLabel = T("시간 [s]"), series, keys, range: fixed, log, bands, note, height, digits = 3, marks }) {
    const spec = { title, keys, height, hover: true };
    let drawn = [];
    const indexAt = (x, t) => {
      let [low, high] = [0, x.length - 1];
      while (high > low) {
        const middle = (low + high + 1) >> 1;
        if (x[middle] <= t + 1e-9) low = middle;
        else high = middle - 1;
      }
      return low;
    };
    spec.draw = (c, v) => {
      drawn = series(v);
      const limits = fixed ? fixed(v) : (() => {
        const all = drawn.flatMap((one) => one.y).filter(Number.isFinite);
        const [low, high] = all.reduce(([a, b], y) => [Math.min(a, y), Math.max(b, y)], [Infinity, -Infinity]);
        const pad = Math.max((high - low) * 0.08, 1e-6);
        return log ? [Math.max(low, 1e-12), high * 1.3] : [low - pad, high + pad];
      })();
      const map = c.axes({ x: [0, v.d.end], y: limits, xLabel, yLabel, log });
      map.inside(() => {
        if (bands) for (const { x, low, high, color } of bands(v)) map.fill([...x.map((t, i) => [t, low[i]]), ...x.map((t, i) => [t, high[i]]).reverse()], color);
        if (marks) marks(v, map);
        for (const { x, y, color, dash, width } of drawn) map.line(x.map((t, i) => [t, y[i]]), color, width || 2, dash);
        map.line([[v.t, log ? limits[0] : limits[0]], [v.t, limits[1]]], COLOR.orange, 1.5);
        const at = v.hover && v.hover.plot === spec && v.hover.at ? clip(v.hover.at[0], 0, v.d.end) : null;
        if (at !== null) map.line([[at, limits[0]], [at, limits[1]]], COLOR.gray, 1, [3, 3]);
        for (const { x, y, color, dash } of drawn) {
          if (dash) continue;
          const i = indexAt(x, at ?? v.t);
          if (Number.isFinite(y[i])) map.dot([x[i], y[i]], 4.5, color);
        }
      });
      return map;
    };
    spec.note = (v) => {
      const hovering = v.hover && v.hover.plot === spec && v.hover.at;
      if (!hovering) return note || T("그래프를 가리키면 값이 보이고, 누르면 그 시각으로 이동한다.");
      const at = clip(v.hover.at[0], 0, v.d.end);
      return `${at.toFixed(2)}: ${drawn.filter((one) => one.name).map(({ x, y, name }) => `${name} ${Number(y[indexAt(x, at)]).toFixed(digits)}`).join(", ")}`;
    };
    spec.click = (v, [t], api) => api.seek(t);
    return spec;
  }

  const UI = { COLOR, clip, deg, rad, range, faded, ticks, page, timePlot };
  return UI;
})();
