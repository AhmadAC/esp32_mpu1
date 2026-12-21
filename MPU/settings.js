// Persistent settings for the MPU app.
//
// Layer 1: localStorage (instant, synchronous) - same as the rest of the app.
// Layer 2: the WebLauncher's own key/value store (via postMessage to the parent).
//          This survives the app's own storage being cleared or its origin changing.
//          Every app setting key is mirrored into it, and restored from it at start-up
//          if localStorage is missing a key.
//
// Usage:  await MPUStore.init();   MPUStore.get("pins", fallback);   MPUStore.set("pins", [..]);

const MPUStore = (() => {
  const SETTINGS_KEY = "mpu_settings_v1";
  const KV_KEY = "mpu_state"; // launcher key (A-Z a-z 0-9 . _ -)
  // Every localStorage key this app uses; all are mirrored to the launcher.
  const MIRROR_KEYS = [
    SETTINGS_KEY,
    "arm_servo_names_v3",
    "arm_button_labels_v1",
    "arm_servo_offsets_v3",
    "claw_trim_range",
    "scissor_lift_range",
    "scissor_lift_speed",
    "arm_scissor_actions_v2"
  ];

  let settings = {};
  let lastMirrored = "";
  let seq = 0;
  const pending = new Map();
  let flags = {}; // per-connection "already restored" flags

  // ---------- launcher bridge ----------
  const hasLauncher = () => {
    try { return window.parent && window.parent !== window; } catch (e) { return false; }
  };

  window.addEventListener("message", (ev) => {
    const d = ev.data;
    if (!d || !d.__wlcapr || !pending.has(d.id)) return;
    const p = pending.get(d.id);
    pending.delete(d.id);
    clearTimeout(p.timer);
    p.resolve(d);
  });

  function bridge(op, extra) {
    return new Promise((resolve) => {
      if (!hasLauncher()) return resolve(null);
      const id = "mpu" + (++seq);
      const timer = setTimeout(() => { pending.delete(id); resolve(null); }, 2000);
      pending.set(id, { resolve, timer });
      try {
        window.parent.postMessage(Object.assign({ __wlcap: 1, id, op, key: KV_KEY }, extra || {}), "*");
      } catch (e) {
        pending.delete(id);
        clearTimeout(timer);
        resolve(null);
      }
    });
  }

  // ---------- local storage helpers ----------
  function lsGet(k) { try { return localStorage.getItem(k); } catch (e) { return null; } }
  function lsSet(k, v) { try { localStorage.setItem(k, v); return true; } catch (e) { return false; } }

  function snapshot() {
    const out = {};
    for (const k of MIRROR_KEYS) {
      const v = lsGet(k);
      if (v !== null) out[k] = v;
    }
    return out;
  }

  async function mirror(force) {
    if (!hasLauncher()) return;
    const snap = JSON.stringify(snapshot());
    if (!force && snap === lastMirrored) return;
    const r = await bridge("kvSet", { value: snap });
    if (r && r.ok) lastMirrored = snap;
  }

  function saveSettings() {
    lsSet(SETTINGS_KEY, JSON.stringify(settings));
    mirror(false);
  }

  // ---------- public API ----------
  async function init() {
    // 1) restore anything localStorage lost from the launcher copy
    let restored = 0;
    const r = await bridge("kvGet");
    if (r && r.ok && r.value) {
      try {
        const saved = JSON.parse(r.value);
        for (const k of MIRROR_KEYS) {
          if (typeof saved[k] === "string" && lsGet(k) === null) {
            if (lsSet(k, saved[k])) restored++;
          }
        }
        lastMirrored = JSON.stringify(snapshot());
      } catch (e) {}
    }
    // 2) load the settings object
    try {
      const s = JSON.parse(lsGet(SETTINGS_KEY) || "{}");
      settings = s && typeof s === "object" ? s : {};
    } catch (e) { settings = {}; }

    // keep the launcher copy fresh (also catches the older per-feature keys)
    setInterval(() => mirror(false), 3000);
    window.addEventListener("pagehide", () => mirror(false));
    document.addEventListener("visibilitychange", () => { if (document.hidden) mirror(false); });
    mirror(false);
    return restored;
  }

  function get(name, fallback) {
    return Object.prototype.hasOwnProperty.call(settings, name) ? settings[name] : fallback;
  }

  function has(name) {
    return Object.prototype.hasOwnProperty.call(settings, name);
  }

  function set(name, value) {
    settings[name] = value;
    saveSettings();
  }

  // Called on every (re)connect so saved settings get re-applied to the board once per connection.
  function onConnected() { flags = {}; }
  function once(flag) {
    if (flags[flag]) return false;
    flags[flag] = true;
    return true;
  }

  return { init, get, has, set, onConnected, once };
})();
