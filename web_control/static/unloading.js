// A short, local notification. Browsers require a gesture to enable Web Audio.
const unloadingSound = (() => {
  let ctx, enabled = false, generation = 0;
  function beep(level) {
    if (!enabled || ctx?.state !== 'running') return;
    const start = ctx.currentTime + .02;
    const urgent = level === 'control';
    for (let i = 0; i < (urgent ? 3 : 2); i++) {
      const at = start + i * (urgent ? .19 : .27);
      const osc = ctx.createOscillator(), gain = ctx.createGain();
      osc.frequency.value = urgent ? 890 : 680;
      gain.gain.setValueAtTime(0, at);
      gain.gain.linearRampToValueAtTime(.11, at + .012);
      gain.gain.exponentialRampToValueAtTime(.0001, at + .155);
      osc.connect(gain).connect(ctx.destination);
      osc.start(at);
      osc.stop(at + .16);
    }
  }
  async function set(on, preview) {
    const ticket = ++generation;
    enabled = false;
    try {
      if (on) {
        ctx ??= new (window.AudioContext || window.webkitAudioContext)();
        await ctx.resume();
        if (ticket === generation && ctx?.state === 'running') {
          enabled = true;
          if (preview) beep(preview);
        }
      } else if (ctx) {
        // Discard queued pulses so unmuting cannot replay a previous alert.
        const previous = ctx;
        ctx = null;
        await previous.close();
      }
    } catch { /* Visual notification remains available without audio. */ }
    return enabled;
  }
  return {set, beep, get enabled() {return enabled;}};
})();

const unloadingPopup = (() => {
  if (!document.getElementById("unloading-alert")) return;
  let active = '', dismissed = '', sounded = '';
  const dialog = document.createElement('dialog');
  dialog.id = 'unload-popup';
  dialog.setAttribute('aria-labelledby', 'unload-title');
  dialog.setAttribute('aria-describedby', 'unload-info');
  dialog.innerHTML = `
    <div class="unload-heading">
      <svg width="26" height="26" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" aria-hidden="true">
        <path d="M5 10a7 7 0 0 1 14 0v4l2 3H3l2-3zM10 20q2 3 4 0M2 7l2-4m18 4-2-4"/>
      </svg><span></span><b></b>
    </div>
    <div class="unload-body">
      <h2 id="unload-title"></h2>
      <p id="unload-info"></p>
      <div class="unload-actions">
        <button type="button" class="unload-sound">알림음 켜기</button>
        <button type="button" class="unload-close" autofocus>알림 닫기</button>
      </div>
    </div>`;
  document.body.append(dialog);
  const find = sel => dialog.querySelector(sel);
  const sound = find('.unload-sound');
  const toggle = document.createElement('button');
  toggle.id = 'unload-toggle';
  toggle.type = 'button';
  if (window.frameElement?.hasAttribute('data-shared-sound')) sound.hidden = true;
  else document.querySelector('header').append(toggle);
  function showSound(on) {
    const label = on ? '알림음 끄기' : '알림음 켜기';
    sound.textContent = label;
    toggle.title = label;
    toggle.setAttribute('aria-label', label);
    toggle.innerHTML = `<svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" aria-hidden="true">
      <path d="M3 9h4l5-4v14l-5-4H3z"/><path d="${on ? 'M15 8q4 4 0 8M18 5q7 7 0 14' : 'M16 9l6 6m0-6-6 6'}"/></svg>`;
  }
  showSound(false);
  function dismiss() {
    dismissed = active;
    dialog.close();
  }
  find('.unload-close').onclick = dismiss;
  dialog.oncancel = e => { e.preventDefault(); dismiss(); };
  toggle.onclick = sound.onclick = async () => {
    const on = await unloadingSound.set(!unloadingSound.enabled, dialog.open ? dialog.dataset.level : 'staff');
    showSound(on);
    if (on) sounded = active;
  };
  return (event, staff) => {
    if (!event) {
      active = '';
      if (dialog.open) dialog.close();
      return;
    }
    const key = JSON.stringify([event.mission_id, event.attempt_id, event.alert_id, event.level]);
    if (active === key) return;
    active = key;
    if (dismissed === key) return;
    const urgent = event.level === 'control';
    dialog.dataset.level = event.level;
    find('.unload-heading span').textContent = urgent ? '관제 지원 요청' : '하역 재알림';
    find('.unload-heading b').textContent = event.waypoint_id;
    find('h2').textContent = event.target_slot + '번 칸에 짐이 남아 있어요';
    find('p').textContent = staff
      ? '해당 칸에서 짐을 꺼낸 뒤 인계를 확인해 주세요.'
      : urgent ? '현장 직원에게 연락해 하역을 도와주세요.' : '직원에게 하역을 다시 안내했어요. 인계 확인을 기다리고 있어요.';
    if (!dialog.open) dialog.showModal();
    if (sounded !== key) {
      unloadingSound.beep(event.level);
      sounded = key;
    }
  };
})();
