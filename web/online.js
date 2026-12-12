// Online features: challenge rooms, a live ranking and share links (server/api.py behind /api/).
// The panel only appears when the page is served together with that server (not on GitHub Pages).
// The simulation still runs in this browser; the server only stores and ranks the reported results.
"use strict";
(() => {
  const API = "api/";
  const params = new URLSearchParams(location.search);
  let room = null, pollTimer = 0, lastSubmitKey = "";

  async function api(path, body) {
    const r = await fetch(API + path, body ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) } : {});
    let d = null;
    try { d = await r.json(); } catch (e) { /* not JSON */ }
    if (!r.ok) {
      const detail = d && d.detail;
      throw new Error(typeof detail === "string" ? detail : detail ? JSON.stringify(detail) : "HTTP " + r.status);
    }
    return d;
  }
  function msg(text, cls) { $("olMsg").textContent = text || ""; $("olMsg").className = "note" + (cls ? " " + cls : ""); }
  function nick() { return $("olNick").value.trim(); }
  function remember() {
    try { localStorage.setItem("lfsim.nick", nick()); if (room) localStorage.setItem("lfsim.room", room.code); } catch (e) { /* ignore */ }
  }
  function pageURL(q) { return location.origin + location.pathname + q; }
  function copy(text) {
    // http:// pages have no navigator.clipboard; fall back to a selected textarea
    if (navigator.clipboard && window.isSecureContext) { navigator.clipboard.writeText(text).catch(() => {}); return; }
    const ta = document.createElement("textarea");
    ta.value = text; ta.style.position = "fixed"; ta.style.opacity = "0";
    document.body.appendChild(ta); ta.select();
    try { document.execCommand("copy"); } catch (e) { /* ignore */ }
    ta.remove();
  }

  // ---------------------------------------------------------------- robot and arena as JSON strings (robotJSON / arenaJSON in app.js)
  function canon(s) {
    const sort = (x) => Array.isArray(x) ? x.map(sort)
      : x && typeof x === "object" ? Object.keys(x).sort().reduce((o, k) => { o[k] = sort(x[k]); return o; }, {}) : x;
    try { return JSON.stringify(sort(JSON.parse(s))); } catch (e) { return String(s); }
  }
  function uniqueName(base, store) { let n = base, i = 2; while (store[n]) n = base + " " + i++; return n; }
  function findByDef(store, def) { const s = canon(JSON.stringify(def)); return Object.keys(store).find((k) => canon(JSON.stringify(store[k])) === s); }
  function setRobot(s) {
    const v = JSON.parse(s);
    if (typeof v === "string") { $("robotSel").value = "p:" + v; return; }
    let name = findByDef(robots, v);
    if (!name) { name = uniqueName(tr("sharedRobot"), robots); robots[name] = v; saveStore("lfsim.robots", robots); fillSelects(); }
    $("robotSel").value = "r:" + name;
  }
  function setArena(s) {
    const v = JSON.parse(s);
    if (typeof v === "string") $("arenaSel").value = "t:" + v;
    else if (v.random) { $("arenaSel").value = "rand:" + v.random.level; $("aseed").value = v.random.seed; }
    else if (v.spec) {
      let name = findByDef(arenas, v.spec);
      if (!name) { name = uniqueName(tr("sharedArena"), arenas); arenas[name] = v.spec; saveStore("lfsim.arenas", arenas); fillSelects(); }
      $("arenaSel").value = "a:" + name;
    }
    arenaControls();
  }
  function loadRoomProgram() {
    // everyone in a room starts from the room's program (a program for another robot would not run)
    if (!room || !room.code_text) return;
    if (room.program && programs.some((p) => p.id === room.program)) $("prog").value = room.program;
    $("code").value = room.code_text;
  }
  function sameAsRoom(arena, robot) { return room && canon(arena) === canon(room.arena) && canon(robot) === canon(room.robot); }

  // ---------------------------------------------------------------- room
  function applyRoom() {
    if (!room || !ready) return;
    setRobot(room.robot); setArena(room.arena); settingsChanged();
  }
  function showRoom() {
    $("olBoard").hidden = !room;
    if (room) $("olBoard").href = "board.html?room=" + room.code;
    updateInfo();
  }
  function updateInfo() {
    if (!room) { $("olInfo").textContent = tr("olNoRoom"); return; }
    let t = tr("olInfo", { code: room.code, title: room.title, players: room.players || 0, runs: room.runs || 0 });
    if (ready && !busy && !sameAsRoom(arenaJSON(), robotJSON())) t += " · " + tr("olDiff");
    $("olInfo").textContent = t;
  }
  async function join(code, quiet) {
    code = (code || "").trim().toUpperCase();
    if (!code) return;
    try {
      room = await api("rooms/" + encodeURIComponent(code));
      $("olRoom").value = room.code;
      loadRoomProgram(); applyRoom(); remember(); startPoll();
      history.replaceState(null, "", "?room=" + room.code);
      if (!quiet) msg(tr("olJoined", { code: room.code }), "ok");
    } catch (e) { room = null; msg(tr("olError", { msg: e.message }), "err"); }
    showRoom();
  }
  async function createRoom() {
    if (!ready || busy) return;
    const opt = $("arenaSel").selectedOptions[0];
    const title = ((opt && opt.textContent) || "Challenge").slice(0, 60);
    try {
      const d = await api("rooms", { title, arena: arenaJSON(), robot: robotJSON(), program: $("prog").value, code: $("code").value });
      room = Object.assign({ players: 0, runs: 0 }, d);
      $("olRoom").value = room.code; remember(); startPoll(); showRoom();
      history.replaceState(null, "", "?room=" + room.code);
      const url = pageURL("?room=" + room.code);
      copy(url); msg(tr("olCreated", { code: room.code, url }), "ok");
    } catch (e) { msg(tr("olError", { msg: e.message }), "err"); }
  }

  // ---------------------------------------------------------------- records and ranking
  async function submit() {
    if (!room) { msg(tr("olNeedRoom"), "err"); return; }
    if (!nick()) { $("olNick").focus(); msg(tr("olNeedNick"), "err"); return; }
    if (busy || !runInputs || (!result && !worlds.length)) { msg(tr("olNeedResult"), "err"); return; }
    if (runInputs.precise) { msg(tr("olNoPrecise"), "err"); return; }     // rooms compare runs of the normal (2D) mode
    if (!sameAsRoom(runInputs.arena, runInputs.robot)) { applyRoom(); msg(tr("olMismatch"), "err"); return; }
    const body = { nickname: nick(), arena: runInputs.arena, robot: runInputs.robot, program: $("prog").value, code: runInputs.code };
    if (result) {
      body.kind = "run";
      body.result = { reason: result.reason, time_s: Math.max(0, +result.time_s || 0), progress_mm: result.progress_mm,
        track_mm: result.track_mm, mean_lat_mm: result.mean_lat_mm };
    } else {
      const fin = worlds.filter((w) => w.result.reason === "finish");
      body.kind = "eval";
      body.worlds = { finished: fin.length, total: worlds.length,
        mean_time_s: fin.length ? fin.reduce((a, w) => a + w.result.time_s, 0) / fin.length : null };
    }
    const key = JSON.stringify([room.code, body.nickname, body.kind, body.result || body.worlds, body.code.length]);
    if (key === lastSubmitKey) { msg(tr("olAlready")); return; }
    $("olSubmit").disabled = true;
    try {
      const d = await api("rooms/" + room.code + "/runs", body);
      lastSubmitKey = key; remember();
      const me = d.ranking.find((r) => r.nickname === body.nickname);
      msg(me && me.rank ? tr("olSubmitted", { rank: me.rank }) : tr("olSubmittedNoRank"), "ok");
      renderRank(d.ranking); refresh();
    } catch (e) { msg(tr("olError", { msg: e.message }), "err"); }
  }
  function renderRank(rows) {
    if (!rows.length) { $("olRank").innerHTML = `<p class="note">${esc(tr("olNoRuns"))}</p>`; return; }
    let h = `<table><tr><th>${esc(tr("olRankH"))}</th><th>${esc(tr("olPlayer"))}</th><th>${esc(tr("olTime"))}</th>`
      + `<th>${esc(tr("olWorlds"))}</th><th>${esc(tr("olTries"))}</th><th></th></tr>`;
    for (const r of rows.slice(0, 15)) {
      const best = r.time_s != null ? r.time_s.toFixed(2) + " s" : r.progress_pct != null ? Math.round(r.progress_pct) + "%" : "–";
      h += `<tr${r.nickname === nick() ? ' class="me"' : ""}><td class="n">${r.rank || "–"}</td><td>${esc(r.nickname)}</td>`
        + `<td class="n">${best}</td><td class="n">${r.worlds != null ? r.worlds + "/" + r.worlds_total : "–"}</td><td class="n">${r.tries}</td>`
        + `<td>${r.run_id ? `<button class="mini" data-run="${r.run_id}">${esc(tr("olLoad"))}</button>` : ""}</td></tr>`;
    }
    $("olRank").innerHTML = h + "</table>";
  }
  async function refresh() {
    if (!room || document.visibilityState !== "visible") return;
    try {
      const d = await api("rooms/" + room.code + "/ranking");
      room.players = d.players; room.runs = d.runs; renderRank(d.rows); updateInfo();
    } catch (e) { /* keep the last table */ }
  }
  function startPoll() { clearInterval(pollTimer); refresh(); pollTimer = setInterval(refresh, 3000); }

  // ---------------------------------------------------------------- share links
  async function share() {
    try {
      const d = await api("shares", { program: $("prog").value, code: $("code").value, arena: arenaJSON(), robot: robotJSON() });
      const url = pageURL("?s=" + d.id);
      copy(url); msg(tr("olShareDone", { url }), "ok");
    } catch (e) { msg(tr("olError", { msg: e.message }), "err"); }
  }
  async function loadShare(id) {
    try {
      const d = await api("shares/" + encodeURIComponent(id));
      if (d.program && programs.some((p) => p.id === d.program)) $("prog").value = d.program;
      $("code").value = d.code; setRobot(d.robot); setArena(d.arena); settingsChanged();
      msg(tr("olShareLoaded"), "ok");
    } catch (e) { msg(tr("olError", { msg: e.message }), "err"); }
  }

  // ---------------------------------------------------------------- wiring
  H.firstReady = () => {
    // First start with ?s=… or ?room=…: load the default program without running it, then the shared setup or room
    const sid = params.get("s"), rc = params.get("room");
    if (!sid && !rc) return false;
    loadProgram($("prog").value, false);
    (async () => { if (sid) await loadShare(sid); if (rc) await join(rc); })();
    return true;
  };
  function placeholders() { $("olRoom").placeholder = tr("roomCode"); $("olNick").placeholder = tr("nickname"); updateInfo(); }
  document.querySelectorAll(".lang button").forEach((b) => b.addEventListener("click", () => setTimeout(placeholders, 0)));
  $("olJoin").addEventListener("click", () => join($("olRoom").value));
  $("olRoom").addEventListener("keydown", (e) => { if (e.key === "Enter") join($("olRoom").value); });
  $("olCreate").addEventListener("click", createRoom);
  $("olSubmit").addEventListener("click", submit);
  $("olShare").addEventListener("click", share);
  $("olNick").addEventListener("change", () => { remember(); refresh(); });
  $("olRank").addEventListener("click", async (e) => {
    const b = e.target.closest("button[data-run]");
    if (!b || busy) return;
    try {
      const d = await api("runs/" + b.dataset.run);
      if (d.program && programs.some((p) => p.id === d.program)) $("prog").value = d.program;
      $("code").value = d.code; settingsChanged();
      msg(tr("olCodeLoaded", { nick: d.nickname }), "ok");
    } catch (err) { msg(tr("olError", { msg: err.message }), "err"); }
  });
  setInterval(() => {
    $("olSubmit").disabled = !room || busy || !runInputs || (!result && !worlds.length);
    $("olCreate").disabled = !ready || busy;
    updateInfo();
  }, 500);

  try {
    $("olNick").value = localStorage.getItem("lfsim.nick") || "";
    if (!params.get("room") && localStorage.getItem("lfsim.room")) $("olRoom").value = localStorage.getItem("lfsim.room");
  } catch (e) { /* ignore */ }
  placeholders();
  api("health").then(() => { $("online").hidden = false; }).catch(() => { $("online").hidden = true; });
})();
