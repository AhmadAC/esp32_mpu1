// Node Setup: the firmware is ONE image for every board. This panel chooses what the connected board is.
//   node_get                     -> NODE:role=receiver,board=yd,ble=ESP32S3-Arm-Receiver
//   node_role sender|receiver    -> saved to flash, the board reboots
//   node_board yd|zero           -> saved to flash, the board reboots
let nodeState = { role: null, board: null };

function handleNodeLine(text) {
  if (!text.startsWith("NODE:")) return false;
  const kv = {};
  text.substring(5).split(",").forEach(part => {
    const eq = part.indexOf("=");
    if (eq > 0) kv[part.substring(0, eq).trim()] = part.substring(eq + 1).trim();
  });
  nodeState.role = kv.role || nodeState.role;
  nodeState.board = kv.board || nodeState.board;
  renderNodeState();
  return true;
}

function renderNodeState() {
  const setActive = (id, on) => {
    const el = document.getElementById(id);
    if (el) el.classList.toggle("active", !!on);
  };
  setActive("node-role-receiver", nodeState.role === "receiver");
  setActive("node-role-sender", nodeState.role === "sender");
  setActive("node-board-yd", nodeState.board === "yd");
  setActive("node-board-zero", nodeState.board === "zero");

  const badge = document.getElementById("node-badge");
  if (badge) {
    if (nodeState.role) {
      const r = nodeState.role === "sender" ? "MPU Sender" : "Arm Receiver";
      const b = nodeState.board === "zero" ? "ESP32-S3-Zero" : "YD DevKitC";
      badge.innerText = `${r} · ${b}`;
      badge.className = "chip chip-ok";
    } else {
      badge.innerText = "Unknown";
      badge.className = "chip chip-warn";
    }
  }
}

function setNodeRole(role) {
  if (typeof isConnected !== "undefined" && !isConnected) {
    showToast("Connect to the board first.", "warn");
    return;
  }
  if (nodeState.role === role) return;
  sendCommand(`node_role ${role}`);
  showToast(`Setting role: ${role}. Board is rebooting...`, "warn");
  appendLog("Node", `Role -> ${role} (board reboots, reconnect afterwards)`);
}

function setNodeBoard(board) {
  if (typeof isConnected !== "undefined" && !isConnected) {
    showToast("Connect to the board first.", "warn");
    return;
  }
  if (nodeState.board === board) return;
  sendCommand(`node_board ${board}`);
  showToast(`Setting board: ${board}. Board is rebooting...`, "warn");
  appendLog("Node", `Board -> ${board} (board reboots, reconnect afterwards)`);
}
