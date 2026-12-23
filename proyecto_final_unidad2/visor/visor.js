// visor.js — anima la simulación generada por almacen.exe (datos.js)
(() => {
  const D = window.DATOS;
  if (!D) { document.body.innerHTML = "<p style='padding:30px'>No se encontró datos.js. Ejecuta primero <b>almacen.exe</b>.</p>"; return; }

  const css = getComputedStyle(document.documentElement);
  const SERIE = [1, 2, 3, 4, 5, 6, 7, 8].map(i => css.getPropertyValue(`--series-${i}`).trim());
  const CRIT = css.getPropertyValue("--critical").trim();
  const WARN = css.getPropertyValue("--warning").trim();
  const GRID = css.getPropertyValue("--grid").trim();

  const filas = D.mapa.length, cols = D.mapa[0].length;
  const fc = x => [Math.floor(x / cols), x % cols];
  const colorRobot = r => SERIE[r % SERIE.length];

  document.getElementById("subSim").textContent =
    `${D.robots} robots atienden ${D.pedidos.length} pedidos por olas. Asignación: ${D.metodo.replace(/_/g, " ")}. ` +
    `Cada tick, cada robot avanza una celda o espera.`;

  // ---------------- simulación ----------------
  const MODOS = { libre: D.libre, coord: D.coord };
  const canv = { libre: document.getElementById("cvLibre"), coord: document.getElementById("cvCoord") };
  const nota = { libre: document.getElementById("notaLibre"), coord: document.getElementById("notaCoord") };
  const est = { libre: document.getElementById("estLibre"), coord: document.getElementById("estCoord") };
  const tMax = Math.max(D.libre.tiempo, D.coord.tiempo);
  const linea = document.getElementById("linea");
  linea.max = tMax;
  let t = 0, jugando = false, vel = 6, vista = "ambas";
  const opc = { rutas: true, estela: true };

  // celdas con choque, indexadas por instante
  const choquesPorT = new Map();
  D.libre.choques.forEach(([tc, c]) => { if (!choquesPorT.has(tc)) choquesPorT.set(tc, []); choquesPorT.get(tc).push(c); });

  function ajustarCanvas(cv) {
    const ancho = cv.clientWidth || 600;
    const celda = ancho / cols;
    const dpr = window.devicePixelRatio || 1;
    cv.width = Math.round(ancho * dpr);
    cv.height = Math.round(celda * filas * dpr);
    cv.style.height = celda * filas + "px";
    return { celda, dpr };
  }

  function posRobot(ruta, tt) {
    const i = Math.min(Math.floor(tt), ruta.length - 1), j = Math.min(i + 1, ruta.length - 1);
    const a = fc(ruta[i]), b = fc(ruta[j]), u = Math.min(1, tt - i);
    return [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u];
  }

  function dibujar(modo) {
    const cv = canv[modo], M = MODOS[modo];
    const { celda: s, dpr } = ajustarCanvas(cv);
    const g = cv.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const tt = Math.min(t, M.tiempo);
    const ti = Math.floor(tt);

    // mapa
    for (let f = 0; f < filas; f++)
      for (let c = 0; c < cols; c++) {
        const ch = D.mapa[f][c], x = c * s, y = f * s;
        if (ch === "#") { g.fillStyle = "#2b2f36"; g.fillRect(x, y, s, s); }
        else if (ch === "S") {
          g.fillStyle = "#c9a46c"; g.fillRect(x + 1, y + 1, s - 2, s - 2);
          g.strokeStyle = "#a9834b"; g.lineWidth = 1; g.strokeRect(x + 3, y + 3, s - 6, s - 6);
        } else {
          g.fillStyle = ch === "E" ? "#cfe9d6" : ch === "P" ? "#dfe6f0" : "#f7f8fa";
          g.fillRect(x, y, s, s);
          g.strokeStyle = GRID; g.lineWidth = 1; g.strokeRect(x + 0.5, y + 0.5, s - 1, s - 1);
          if (ch === "E" || ch === "P") {
            g.fillStyle = ch === "E" ? "#008a17" : "#8a9ab0";
            g.font = `600 ${s * 0.5}px Segoe UI, sans-serif`; g.textAlign = "center"; g.textBaseline = "middle";
            g.fillText(ch, x + s / 2, y + s / 2 + 1);
          }
        }
      }

    const caja = (x, y, lado, id) => {
      g.fillStyle = "#f47230"; g.strokeStyle = "#fff"; g.lineWidth = 1.5;
      g.beginPath(); g.roundRect(x - lado / 2, y - lado / 2, lado, lado, 3); g.fill(); g.stroke();
      if (id !== undefined && s > 16) {
        g.fillStyle = "#fff"; g.font = `600 ${lado * 0.55}px Segoe UI, sans-serif`;
        g.textAlign = "center"; g.textBaseline = "middle"; g.fillText(id, x, y + 0.5);
      }
    };

    // pedidos esperando en su punto de recogida
    let entregados = 0;
    const activa = {};
    M.tareas.forEach(ta => {
      if (ta.tEntrega <= tt) entregados++;
      if (ta.tInicio <= tt && tt < ta.tFin) activa[ta.robot] = ta;
      if (ta.tInicio <= tt && tt < ta.tRecogida) {
        const [f, c] = fc(ta.recogida);
        caja(c * s + s / 2, f * s + s / 2, s * 0.62, ta.pedido);
      }
    });

    // rutas planeadas (desde ahora hasta que el robot vuelve)
    if (opc.rutas)
      M.rutas.forEach((ruta, r) => {
        const ta = activa[r]; if (!ta) return;
        g.strokeStyle = colorRobot(r); g.globalAlpha = 0.45; g.lineWidth = 2; g.setLineDash([4, 4]);
        g.beginPath();
        const [pf, pc] = posRobot(ruta, tt);
        g.moveTo(pc * s + s / 2, pf * s + s / 2);
        for (let k = ti + 1; k <= ta.tFin; k++) { const [f, c] = fc(ruta[k]); g.lineTo(c * s + s / 2, f * s + s / 2); }
        g.stroke(); g.setLineDash([]); g.globalAlpha = 1;
      });

    // estela
    if (opc.estela)
      M.rutas.forEach((ruta, r) => {
        g.strokeStyle = colorRobot(r); g.lineWidth = s * 0.18; g.lineCap = "round";
        for (let k = Math.max(0, ti - 6); k < ti; k++) {
          const [f1, c1] = fc(ruta[k]), [f2, c2] = fc(ruta[k + 1]);
          if (f1 === f2 && c1 === c2) continue;
          g.globalAlpha = 0.08 + 0.05 * (k - ti + 6);
          g.beginPath(); g.moveTo(c1 * s + s / 2, f1 * s + s / 2); g.lineTo(c2 * s + s / 2, f2 * s + s / 2); g.stroke();
        }
        g.globalAlpha = 1;
      });

    // robots
    let esperando = 0;
    M.rutas.forEach((ruta, r) => {
      const [f, c] = posRobot(ruta, tt);
      const x = c * s + s / 2, y = f * s + s / 2, rad = s * 0.38;
      const ta = activa[r];
      const quieto = ta && ti + 1 < ruta.length && ruta[ti] === ruta[ti + 1] && ti < ta.tFin;
      if (quieto) {
        esperando++;
        g.strokeStyle = WARN; g.lineWidth = 3;
        g.beginPath(); g.arc(x, y, rad + 3.5, 0, Math.PI * 2); g.stroke();
      }
      g.fillStyle = colorRobot(r); g.strokeStyle = "#fff"; g.lineWidth = 2;
      g.beginPath(); g.arc(x, y, rad, 0, Math.PI * 2); g.fill(); g.stroke();
      g.fillStyle = "#fff"; g.font = `700 ${s * 0.38}px Segoe UI, sans-serif`;
      g.textAlign = "center"; g.textBaseline = "middle"; g.fillText(r + 1, x, y + 0.5);
      if (ta && ta.tRecogida <= tt && tt < ta.tEntrega) caja(x + rad * 0.75, y - rad * 0.75, s * 0.42);
    });

    // choques (solo existen sin coordinación)
    let choquesHasta = 0;
    if (modo === "libre") {
      D.libre.choques.forEach(([tc]) => { if (tc <= tt) choquesHasta++; });
      for (let k = ti - 2; k <= ti + 1; k++) {
        const lista = choquesPorT.get(k); if (!lista) continue;
        const edad = tt - k;
        if (edad < -0.3 || edad > 2.2) continue;
        lista.forEach(cel => {
          const [f, c] = fc(cel);
          const x = c * s + s / 2, y = f * s + s / 2;
          const a = Math.max(0, 1 - Math.max(0, edad) / 2.2);
          g.globalAlpha = a;
          g.fillStyle = CRIT; g.beginPath(); g.arc(x, y, s * 0.3, 0, Math.PI * 2); g.fill();
          g.strokeStyle = CRIT; g.lineWidth = 3;
          g.beginPath(); g.arc(x, y, s * (0.5 + Math.max(0, edad) * 0.6), 0, Math.PI * 2); g.stroke();
          g.globalAlpha = 1;
        });
      }
    }

    const ola = M.olas.filter(o => o <= tt).length;
    const choques = modo === "libre" ? choquesHasta : 0;
    const dato = (nombre, valor, clase = "") => `<div class="dato ${clase}"><span>${nombre}</span><b>${valor}</b></div>`;
    est[modo].innerHTML = dato("Tiempo (ticks)", ti) + dato("Ola", `${ola}/${M.olas.length}`) +
      dato("Entregados", `${entregados}/${D.pedidos.length}`) + dato("Choques", choques, choques ? "mal" : "bien");
    nota[modo].textContent = t >= M.tiempo ? "Terminado" : modo === "coord" && esperando ? `Robots esperando: ${esperando}` : "";
  }

  function dibujarTodo() {
    if (vista !== "coord") dibujar("libre");
    if (vista !== "libre") dibujar("coord");
    linea.value = t;
  }

  // controles
  const btnPlay = document.getElementById("btnPlay");
  const setJugando = v => { jugando = v; btnPlay.textContent = v ? "⏸ Pausa" : "▶ Reproducir"; };
  btnPlay.onclick = () => { if (t >= tMax) t = 0; setJugando(!jugando); };
  document.getElementById("btnAtras").onclick = () => { setJugando(false); t = Math.max(0, Math.ceil(t) - 1); dibujarTodo(); };
  document.getElementById("btnAdelante").onclick = () => { setJugando(false); t = Math.min(tMax, Math.floor(t) + 1); dibujarTodo(); };
  linea.oninput = () => { setJugando(false); t = +linea.value; dibujarTodo(); };
  const velIn = document.getElementById("vel");
  velIn.oninput = () => { vel = +velIn.value; document.getElementById("velTxt").textContent = vel; };
  document.getElementById("chkRutas").onchange = e => { opc.rutas = e.target.checked; dibujarTodo(); };
  document.getElementById("chkEstela").onchange = e => { opc.estela = e.target.checked; dibujarTodo(); };
  const ponerVista = v => {
    vista = v;
    document.querySelectorAll("#grupoVista button").forEach(x => x.classList.toggle("activo", x.dataset.v === v));
    document.getElementById("vistaLibre").style.display = v === "coord" ? "none" : "";
    document.getElementById("vistaCoord").style.display = v === "libre" ? "none" : "";
    document.getElementById("vistas").classList.toggle("una", v !== "ambas");
    dibujarTodo();
  };
  document.querySelectorAll("#grupoVista button").forEach(b => b.onclick = () => ponerVista(b.dataset.v));
  document.addEventListener("keydown", e => {
    if (e.target.tagName === "INPUT" && e.target.type !== "checkbox" && e.target.type !== "range") return;
    if (e.code === "Space") { e.preventDefault(); btnPlay.click(); }
    if (e.code === "ArrowRight") document.getElementById("btnAdelante").click();
    if (e.code === "ArrowLeft") document.getElementById("btnAtras").click();
  });

  let ultimo = performance.now();
  function bucle(ahora) {
    const dt = (ahora - ultimo) / 1000; ultimo = ahora;
    if (jugando) {
      t = Math.min(tMax, t + dt * vel);
      if (t >= tMax) setJugando(false);
      dibujarTodo();
    }
    requestAnimationFrame(bucle);
  }
  window.addEventListener("resize", dibujarTodo);
  // Modo captura: visor/index.html?captura=libre&t=12 muestra solo ese lienzo (para imágenes)
  const qs = new URLSearchParams(location.search);
  if (qs.get("captura")) {
    const m = qs.get("captura");
    t = +(qs.get("t") || 0);
    if (qs.get("rutas") === "0") opc.rutas = false;
    const cvSolo = canv[m];
    document.body.innerHTML = "";
    document.body.style.cssText = "margin:0;background:#2b2f36";
    cvSolo.style.borderRadius = "0";
    cvSolo.style.width = "100vw"; cvSolo.style.display = "block";
    document.body.append(cvSolo);
    vista = m === "libre" ? "libre" : "coord";
    dibujar(m);
    return;
  }
  ponerVista("libre");
  requestAnimationFrame(bucle);
})();
