// Override presentation only. Input and pose transport stay in the reviewed V4 app.
Object.assign(HG_DAGGER_MODE_LABELS, {
  POLICY_ACTIVE: '外部控制，按任一 Grip 接管',
  EXPERT_ACTIVE: '人工纠错，松开 Grip 只保持',
  FAILURE_HOLD: '保持当前位置'
});

ensureHgControlsHud = function () {
  if (state.hgControlsHud) return state.hgControlsHud;
  const hud = createHgCanvasHud('hg-dagger-controls-hud', 144, 0.37);
  if (!hud) return null;
  drawHgPanelBackground(hud, 0.48);
  hud.context.fillStyle = '#F0F4F8';
  hud.context.font = '500 30px sans-serif';
  hud.context.fillText('握持接管，松开保持；B 成功保存', 32, 47);
  hud.context.fillText('Y 短按松开：丢弃；按住 1 秒：失败保存（松开确认）', 32, 99);
  hud.texture.needsUpdate = true;
  return state.hgControlsHud = hud;
};

hgDaggerVisualState = function (status) {
  const label = status?.blocked ? '会话异常，控制已锁定' :
    status?.closing ? '正在结束录制，等待保存结果' :
    HG_DAGGER_MODE_LABELS[status?.mode] || '等待网关';
  return {key: label, label, color: status?.blocked ? '#FF6B6B' : '#7DFFCF', notice: false};
};

const collectorOriginalHud = updateHgStatusHud;
updateHgStatusHud = function (status, options) {
  if (status) status.prompt = hgDaggerVisualState(status).label;
  collectorOriginalHud(status, options);
  state.teleop.lastHgDaggerMode = status?.mode || null;
  state.teleop.lastHgDaggerHapticToken = status?.haptic_token ?? null;
};
// Browser connection never arms motors. Only a local operator may enable hardware.
maybeEnableAfterFreshVr = async function () { cancelDeferredHardwareEnable('请在机器人端确认控制权'); };
setHardwareButtonText = function (button) { if (button) button.textContent = '进入 VR'; };
finishHardwareEnableHold = function (event) {
  const confirmed = state.teleop.holdTriggered;
  state.teleop.holdTriggered = false;
  cancelHardwareEnableHold();
  if (confirmed) { event?.preventDefault(); void enterVr(); }
};
