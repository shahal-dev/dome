/* IUB CORE: open any PDF link in a side panel, rendered with PDF.js, with download and full-screen buttons. */
(() => {
  const PDFJS = "https://cdnjs.cloudflare.com/ajax/libs/pdf.js/3.11.174/";
  let lib = null, doc = null, scale = 1, token = 0, current = null;
  const css = `
  .pdfv{position:fixed;top:0;right:0;bottom:0;width:min(820px,100vw);z-index:200;background:#0e1528;border-left:1px solid #26314f;
    box-shadow:-18px 0 40px rgba(0,0,0,.45);display:flex;flex-direction:column;transform:translateX(102%);transition:transform .22s ease}
  .pdfv.open{transform:none}
  .pdfv header{display:flex;align-items:center;gap:8px;padding:10px 12px;border-bottom:1px solid #26314f;background:#121a30;font:14px system-ui,sans-serif;color:#e8ecf5}
  .pdfv header b{flex:1;overflow:hidden;text-overflow:ellipsis;white-space:nowrap;font-weight:600}
  .pdfv header a,.pdfv header button{background:#18223d;border:1px solid #26314f;color:#e8ecf5;border-radius:8px;padding:5px 10px;font:600 13px system-ui,sans-serif;text-decoration:none;cursor:pointer}
  .pdfv header a:hover,.pdfv header button:hover{border-color:#f2a93b}
  .pdfv header .zoom{min-width:48px;text-align:center;color:#9aa6c2;font-size:12.5px}
  .pdfv .pages{flex:1;overflow:auto;padding:14px;display:flex;flex-direction:column;align-items:center;gap:14px;background:#0b1020}
  .pdfv canvas{background:#fff;box-shadow:0 2px 12px rgba(0,0,0,.4);max-width:none}
  .pdfv .msg{color:#9aa6c2;font:14px system-ui,sans-serif;padding:30px;text-align:center}
  .pdfv-shade{position:fixed;inset:0;z-index:199;background:rgba(4,7,15,.35);opacity:0;pointer-events:none;transition:opacity .2s}
  .pdfv-shade.open{opacity:1;pointer-events:auto}
  @media (min-width:1300px){.pdfv-shade{background:transparent}}
  a.pdf-link::after{content:"PDF";font:700 10px system-ui,sans-serif;letter-spacing:.4px;margin-left:6px;padding:1px 5px;border-radius:4px;border:1px solid #5cc8ff;color:#5cc8ff;vertical-align:1px}
  `;
  const st = document.createElement("style"); st.textContent = css; document.head.appendChild(st);
  const shade = document.createElement("div"); shade.className = "pdfv-shade";
  const panel = document.createElement("aside"); panel.className = "pdfv"; panel.setAttribute("aria-label", "Document viewer");
  panel.innerHTML = `<header><b class="t">Document</b><button class="zo" title="Zoom out">−</button><span class="zoom">100%</span><button class="zi" title="Zoom in">+</button>
    <a class="dl" download title="Download">Download</a><a class="nw" target="_blank" rel="noopener" title="Open in a new tab">Open ↗</a><button class="x" title="Close (Esc)">✕</button></header>
    <div class="pages"><div class="msg">Loading…</div></div>`;
  document.body.append(shade, panel);
  const pages = panel.querySelector(".pages");
  const load = () => lib ? Promise.resolve(lib) : new Promise((res, rej) => {
    const s = document.createElement("script"); s.src = PDFJS + "pdf.min.js";
    s.onload = () => { lib = window.pdfjsLib; lib.GlobalWorkerOptions.workerSrc = PDFJS + "pdf.worker.min.js"; res(lib); };
    s.onerror = rej; document.head.appendChild(s);
  });
  async function render() {
    const my = ++token; pages.innerHTML = "";
    const w = pages.clientWidth - 28;
    for (let i = 1; i <= doc.numPages; i++) {
      const pg = await doc.getPage(i); if (my !== token) return;
      const base = pg.getViewport({ scale: 1 }), fit = w / base.width, vp = pg.getViewport({ scale: fit * scale });
      const dpr = Math.min(window.devicePixelRatio || 1, 2), c = document.createElement("canvas");
      c.width = Math.floor(vp.width * dpr); c.height = Math.floor(vp.height * dpr); c.style.width = vp.width + "px"; c.style.height = vp.height + "px";
      pages.appendChild(c);
      await pg.render({ canvasContext: c.getContext("2d"), viewport: vp, transform: [dpr, 0, 0, dpr, 0, 0] }).promise;
    }
  }
  async function open(href, title) {
    current = href; scale = 1; panel.querySelector(".zoom").textContent = "100%";
    panel.querySelector(".t").textContent = title; panel.querySelector(".dl").href = href; panel.querySelector(".nw").href = href;
    pages.innerHTML = '<div class="msg">Loading…</div>';
    panel.classList.add("open"); shade.classList.add("open");
    try { await load(); doc = await lib.getDocument(href).promise; if (current === href) await render(); }
    catch (e) { pages.innerHTML = `<div class="msg">This document could not be shown here. <a href="${href}" download>Download it</a> instead.</div>`; }
  }
  function close() { panel.classList.remove("open"); shade.classList.remove("open"); token++; current = null; }
  panel.querySelector(".x").onclick = close; shade.onclick = close;
  addEventListener("keydown", e => { if (e.key === "Escape" && panel.classList.contains("open")) close(); });
  const zoom = f => { if (!doc) return; scale = Math.max(0.5, Math.min(4, scale * f)); panel.querySelector(".zoom").textContent = Math.round(scale * 100) + "%"; render(); };
  panel.querySelector(".zi").onclick = () => zoom(1.25); panel.querySelector(".zo").onclick = () => zoom(0.8);
  let rt; addEventListener("resize", () => { if (!doc || !current) return; clearTimeout(rt); rt = setTimeout(render, 250); });
  document.querySelectorAll('a[href$=".pdf"]').forEach(a => { if (!a.hasAttribute("download") && !a.closest(".pdfv")) a.classList.add("pdf-link"); });
  document.addEventListener("click", e => {
    const a = e.target.closest && e.target.closest('a[href$=".pdf"]');
    if (!a || a.closest(".pdfv") || a.hasAttribute("download") || e.ctrlKey || e.metaKey || e.shiftKey) return;
    e.preventDefault();
    open(a.getAttribute("href"), a.dataset.title || a.textContent.trim() || "Document");
  });
})();
