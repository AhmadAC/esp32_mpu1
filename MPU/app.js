function handleSendCustom(e) {
  e.preventDefault();
  const input = document.getElementById("cmd-input");
  const val = input.value.trim();
  if (!val) return;
  sendCommand(val);
  input.value = "";
}

window.addEventListener("DOMContentLoaded", async () => {
  // Restore saved settings (local storage + launcher copy) before any UI is built
  try { await MPUStore.init(); } catch (e) {}
  initBackendUI();
  initServoStorage();
  initActionsStorage();
  initImuUI();
  initSavedPrefs();
});
