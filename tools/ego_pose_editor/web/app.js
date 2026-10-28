/* ICN pose editor: offline browser UI. Compass headings are clockwise from north. */
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const planeEditorLink = $('plane-editor-link');
  if (planeEditorLink) {
    const target = new URL(window.location.href);
    target.port = '8766';
    target.pathname = '/';
    target.search = '';
    target.hash = '';
    planeEditorLink.href = target.href;
  }
  const WORLD = 256 * 2 ** 19;
  const COLORS = { manual: '#ffca73', interpolated: '#5bd4bf', nav_fusion: '#78abf9' };
  const SOURCE = { manual: '직접 입력', interpolated: '보간', nav_fusion: '기존 nav_fusion 측위' };
  const state = {
    dataset: null, scene: null, frames: [], labels: null, index: 0,
    loading: true, mode: 'position', dirty: false, draft: null, saveError: false,
    saving: null, mutation: null, pendingSceneUse: null, navigating: false, playback: 0, timer: null,
    generation: 0, imageGeneration: 0, imageLoading: false, imageReady: false, mapImage: null,
    map: { x: 0, y: 0, scale: 1, width: 0, height: 0, ready: false },
    drag: null, tileCache: new Map(), tileQueue: [], tilePending: 0,
    patchCache: new Map(), patchEnabledByScene: new Map(), patchPending: 0,
  };
  const canvas = $('map-canvas');
  const ctx = canvas.getContext('2d');
  const overview = $('overview-canvas');
  const overviewCtx = overview.getContext('2d');
  let drawScheduled = false;
  const normalizeHeading = value => ((value % 360) + 360) % 360;
  function project(pose) {
    const lat = Math.max(-85.05112878, Math.min(85.05112878, pose[0]));
    const sin = Math.sin(lat * Math.PI / 180);
    return [(pose[1] + 180) / 360 * WORLD, (0.5 - Math.log((1 + sin) / (1 - sin)) / (4 * Math.PI)) * WORLD];
  }
  function unproject(x, y, heading = 0) {
    return [Math.atan(Math.sinh(Math.PI * (1 - 2 * y / WORLD))) * 180 / Math.PI, x / WORLD * 360 - 180, normalizeHeading(heading)];
  }
  const frameLabel = () => state.labels?.frames[state.index] || null;
  const frameSceneUse = frame => typeof frame?.scene_use === 'boolean' ? frame.scene_use : !!state.labels?.scene_use;
  const currentSceneUse = () => frameSceneUse(frameLabel());
  const currentPose = () => state.dirty ? state.draft : frameLabel()?.pose || null;
  const worldToScreen = (x, y) => [(x - state.map.x) * state.map.scale + state.map.width / 2, (y - state.map.y) * state.map.scale + state.map.height / 2];
  const screenToWorld = (x, y) => [(x - state.map.width / 2) / state.map.scale + state.map.x, (y - state.map.height / 2) / state.map.scale + state.map.y];
  function notice(message = '') { $('notice').textContent = message; $('notice').hidden = !message; }
  function saveStatus(text, type = '') { $('save-status').textContent = text; $('save-status').className = `save-status ${type}`; }
  function idle() { return !!state.scene && !state.loading && !state.mutation && !state.navigating; }
  function updateControls() {
    const available = !!state.scene && !state.loading;
    const locked = !available || !!state.mutation || !!state.saving || state.navigating || !!state.drag;
    for (const id of ['undo', 'interpolate', 'apply-pose', 'scene-use']) $(id).disabled = locked;
    $('apply-pose').disabled = locked || !state.imageReady;
    for (const id of ['latitude', 'longitude', 'heading']) $(id).disabled = locked || !state.imageReady;
    $('frame-slider').disabled = !available || !!state.mutation || !!state.drag;
    $('prev-frame').disabled = !available || state.index === 0;
    $('next-frame').disabled = !available || state.index === state.frames.length - 1;
    $('play-forward').disabled = !available || !!state.mutation;
    $('play-reverse').disabled = !available || !!state.mutation;
    $('retry-save').hidden = !state.saveError;
    renderFrameUse();
  }
  async function request(url, body) {
    let response;
    try { response = await fetch(url, body === undefined ? {} : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }); }
    catch (_) { throw new Error('서버에 연결할 수 없습니다. 로컬 서버가 실행 중인지 확인하세요.'); }
    let result;
    try { result = await response.json(); } catch (_) { throw new Error(`서버 응답을 읽을 수 없습니다 (${response.status}).`); }
    if (!response.ok) throw new Error(typeof result.error === 'string' ? result.error : result.error?.message || result.message || `요청 실패 (${response.status})`);
    return result;
  }
  function applyLabels(labels) {
    if (!labels || labels.scene_id !== state.scene.id || !Array.isArray(labels.frames)) throw new Error('다른 구간의 라벨 응답입니다. 새로고침 후 확인하세요.');
    state.labels = labels;
    state.labelById = new Map(labels.frames.map(frame => [frame.id, frame]));
    // Backend labels use the same ordered IDs as the scene frames. Resolve by ID nonetheless.
    state.labels.frames = state.frames.map(frame => state.labelById.get(frame.id) || { id: frame.id, pose: null, pose_source: null, manual_keyframe: false });
    renderPose(); renderFrameUse(); renderTimeline(); renderSceneList();
  }
  function editPose(pose) {
    state.draft = pose ? [pose[0], pose[1], normalizeHeading(pose[2])] : null;
    state.dirty = true; state.saveError = false;
    saveStatus('수정 중', 'saving'); renderPose(); updateControls();
  }
  async function flushEdit() {
    if (state.saving) { const saved = await state.saving; return saved && state.dirty ? flushEdit() : saved; }
    if (!state.dirty) return true;
    const sceneId = state.scene.id;
    const frameId = state.frames[state.index].id;
    const pose = state.draft ? [...state.draft] : null;
    const generation = state.generation;
    saveStatus('저장 중…', 'saving'); state.saveError = false;
    state.saving = (async () => {
      try {
        const result = await request('/api/edit', { scene_id: sceneId, revision: state.labels.revision, frame_id: frameId, pose });
        if (generation !== state.generation) return false;
        state.dirty = false; state.draft = null;
        applyLabels(result.labels); saveStatus('✓ 저장됨', 'saved'); notice();
        return true;
      } catch (error) {
        state.saveError = true; stopPlayback(); saveStatus('저장 실패', 'error');
        notice(`저장하지 못했습니다: ${error.message} 수정 내용은 화면에 유지됩니다. 저장 재시도 후 이동하세요.`);
        return false;
      } finally { state.saving = null; updateControls(); }
    })();
    updateControls();
    return state.saving;
  }
  async function mutate(endpoint, extra = {}) {
    if (!idle() || state.drag || state.saving) { updateControls(); return; }
    if (endpoint === '/api/scene-use') state.pendingSceneUse = extra.scene_use;
    stopPlayback(); state.mutation = endpoint; updateControls();
    if (!await flushEdit()) { state.mutation = null; state.pendingSceneUse = null; updateControls(); return; }
    saveStatus('저장 중…', 'saving'); updateControls();
    try {
      const result = await request(endpoint, { scene_id: state.scene.id, revision: state.labels.revision, ...extra });
      applyLabels(result.labels); saveStatus('✓ 저장됨', 'saved'); notice();
      if (endpoint === '/api/interpolate') notice(`${result.changed ?? 0}개 프레임의 위치·방향을 보간해 저장했습니다.`);
    } catch (error) { saveStatus('작업 실패', 'error'); notice(error.message); }
    finally { state.mutation = null; state.pendingSceneUse = null; updateControls(); }
  }
  function setSceneUse(enabled) {
    const frame = state.frames[state.index];
    if (!frame) { updateControls(); return; }
    return mutate('/api/scene-use', { frame_id: frame.id, scene_use: enabled });
  }
  function stopPlayback() {
    state.playback = 0; clearTimeout(state.timer); state.timer = null;
    $('play-forward').textContent = '▶ 재생'; $('play-forward').setAttribute('aria-pressed', 'false');
    $('play-reverse').textContent = '◀ 역재생'; $('play-reverse').setAttribute('aria-pressed', 'false');
  }
  function play(direction) {
    if (!idle() || state.drag) return;
    if (state.playback === direction) { stopPlayback(); return; }
    stopPlayback(); state.playback = direction;
    const button = $(direction === 1 ? 'play-forward' : 'play-reverse');
    button.textContent = 'Ⅱ 정지'; button.setAttribute('aria-pressed', 'true');
    schedulePlayback();
  }
  function schedulePlayback() {
    clearTimeout(state.timer);
    if (!state.playback) return;
    state.timer = setTimeout(async () => {
      if (state.imageLoading) { schedulePlayback(); return; }
      const direction = state.playback;
      const next = state.index + direction;
      if (!direction || next < 0 || next >= state.frames.length) { stopPlayback(); return; }
      const moved = await navigateFrame(next, true);
      if (!moved || next === 0 || next === state.frames.length - 1) { stopPlayback(); return; }
      if (state.playback === direction) schedulePlayback();
    }, 1000 / Number($('playback-speed').value));
  }
  async function navigateFrame(index, fromPlayback = false) {
    if (!fromPlayback) stopPlayback();
    index = Math.max(0, Math.min(state.frames.length - 1, Number(index)));
    if (!idle() || state.drag || !Number.isFinite(index)) { $('frame-slider').value = state.index; return false; }
    if (index === state.index) return true;
    state.navigating = true; updateControls();
    try {
      if (!await flushEdit()) { $('frame-slider').value = state.index; return false; }
      state.index = index; showFrame(); return true;
    } finally { state.navigating = false; updateControls(); }
  }
  async function loadScene(id) {
    if (state.scene?.id === id || state.loading && state.dataset === null || state.navigating || state.mutation || state.drag) return;
    stopPlayback();
    state.navigating = true; updateControls();
    if (!await flushEdit()) { state.navigating = false; updateControls(); return; }
    state.loading = true; state.navigating = false;
    const generation = ++state.generation;
    ++state.imageGeneration; state.imageReady = false; state.imageLoading = true;
    saveStatus('불러오는 중…'); $('camera-loading').hidden = false; updateControls();
    try {
      const result = await request(`/api/scene?id=${encodeURIComponent(id)}`);
      if (generation !== state.generation) return;
      if (!Array.isArray(result.frames) || !result.frames.length) throw new Error('이 구간에 표시할 이미지가 없습니다.');
      state.scene = result.scene; state.frames = result.frames; state.index = 0;
      renderPatchControls();
      state.dirty = false; state.draft = null; state.saveError = false;
      applyLabels(result.labels);
      $('scene-title').textContent = state.scene.name;
      $('source-name').textContent = state.scene.source === '260112' ? '260112 · NAV_FUSION 검수' : 'THORLANE · 전방 카메라';
      $('frame-slider').max = state.frames.length - 1;
      saveStatus('✓ 저장됨', 'saved'); notice();
      state.loading = false; showFrame(); renderSceneList();
    } catch (error) {
      if (generation !== state.generation) return;
      state.loading = false; stopPlayback(); saveStatus('불러오기 실패', 'error'); notice(error.message);
      if (state.scene) showFrame();
      else { state.imageLoading = false; $('camera-loading').textContent = '이미지를 불러올 수 없습니다'; }
    } finally { if (generation === state.generation) updateControls(); }
  }
  function renderSceneList() {
    if (!state.dataset) return;
    const query = $('scene-search').value.toLowerCase();
    const scenes = state.dataset.scenes.filter(scene => `${scene.name} ${scene.id} ${scene.source}`.toLowerCase().includes(query));
    const nav = $('scene-list'), scrollTop = nav.scrollTop, scrollLeft = nav.scrollLeft; nav.replaceChildren();
    $('scene-count').textContent = `${scenes.length} / ${state.dataset.scenes.length}`;
    for (const source of ['thorlane', '260112']) {
      const group = scenes.filter(scene => scene.source === source);
      if (!group.length) continue;
      const heading = document.createElement('div'); heading.className = 'scene-group-label'; heading.textContent = source === 'thorlane' ? 'THORLANE' : '260112 · 측위 검수'; nav.append(heading);
      for (const scene of group) {
        const button = document.createElement('button'); button.className = `scene-item${scene.id === state.scene?.id ? ' active' : ''}`;
        button.setAttribute('aria-current', scene.id === state.scene?.id ? 'true' : 'false'); button.dataset.sceneId = scene.id;
        const title = document.createElement('strong'); title.textContent = scene.name;
        const meta = document.createElement('span'); meta.className = 'scene-meta';
        const count = document.createElement('span'); count.textContent = `${Number(scene.frame_count).toLocaleString()} 프레임`;
        const status = document.createElement('span'); status.textContent = source === '260112' ? '기존 위치 검수' : '위치 입력';
        if (scene.id === state.scene?.id && state.labels?.scene_use) { const dot = document.createElement('i'); dot.className = 'scene-use-dot'; status.append(dot); }
        meta.append(count, status); button.append(title, meta); button.addEventListener('click', () => loadScene(scene.id)); nav.append(button);
      }
    }
    nav.scrollTop = scrollTop; nav.scrollLeft = scrollLeft;
  }
  function formatDuration(seconds) {
    if (!Number.isFinite(seconds)) return '—';
    const s = Math.max(0, Math.round(seconds));
    return `${String(Math.floor(s / 3600)).padStart(2, '0')}:${String(Math.floor(s % 3600 / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
  }
  function showFrame() {
    const frame = state.frames[state.index];
    $('frame-slider').value = state.index;
    $('frame-counter').textContent = `${(state.index + 1).toLocaleString()} / ${state.frames.length.toLocaleString()} 프레임`;
    $('frame-name').textContent = frame.id;
    $('frame-name').title = frame.id;
    const first = Number(state.frames[0].time_s), last = Number(state.frames.at(-1).time_s), now = Number(frame.time_s);
    $('frame-time').textContent = Number.isFinite(now) ? `+ ${formatDuration(now - first)}` : '시간 정보 없음';
    $('duration-label').textContent = `${formatDuration(now - first)} / ${formatDuration(last - first)}`;
    const token = ++state.imageGeneration;
    const image = new Image();
    $('camera-loading').hidden = false; state.imageLoading = true; state.imageReady = false;
    image.onload = () => { if (token !== state.imageGeneration) return; state.imageLoading = false; state.imageReady = true; $('camera-image').src = image.src; $('camera-loading').hidden = true; updateControls(); };
    image.onerror = () => { if (token !== state.imageGeneration) return; state.imageLoading = false; state.imageReady = false; stopPlayback(); $('camera-image').removeAttribute('src'); $('camera-loading').textContent = '이미지를 불러올 수 없습니다'; $('camera-loading').hidden = false; notice(`프레임 이미지를 읽지 못했습니다: ${frame.id} 이전/다음 프레임으로 이동한 뒤 돌아오면 다시 불러옵니다.`); updateControls(); };
    $('camera-loading').textContent = '이미지 불러오는 중…';
    image.src = `/media?scene=${encodeURIComponent(state.scene.id)}&frame=${encodeURIComponent(frame.id)}`;
    const pose = currentPose();
    if (pose && $('follow-pose').checked) { const point = project(pose); state.map.x = point[0]; state.map.y = point[1]; }
    renderPose(); renderTimeline(); updateControls();
  }
  function renderPose() {
    const pose = currentPose();
    const label = frameLabel();
    const source = state.dirty ? 'manual' : label?.pose_source;
    const badge = $('frame-source'); badge.className = `badge ${source === 'nav_fusion' ? 'nav' : source || ''}`;
    badge.textContent = pose ? SOURCE[source] || '기존 위치' : '위치 없음';
    $('pose-overlay-value').textContent = pose ? `${pose[0].toFixed(7)}, ${pose[1].toFixed(7)}  ·  ${normalizeHeading(pose[2]).toFixed(1)}°` : '지도를 클릭해 위치를 입력하세요';
    $('pose-overlay-source').textContent = pose ? `${SOURCE[source] || '기존 위치'}${label?.manual_keyframe || state.dirty ? ' · 보간 기준점' : ''}` : '위치 모드에서 입력한 뒤 방향 모드로 전방을 맞추세요';
    $('latitude').value = pose ? pose[0].toFixed(7) : '';
    $('longitude').value = pose ? pose[1].toFixed(7) : '';
    $('heading').value = pose ? normalizeHeading(pose[2]).toFixed(1) : '';
    scheduleDraw();
  }
  function renderFrameUse() {
    const enabled = state.pendingSceneUse ?? currentSceneUse();
    $('scene-use').checked = enabled;
    $('frame-use-status').textContent = `현재 프레임 ${enabled ? '사용' : '미사용'}${frameLabel()?.scene_use_keyframe ? ' · 사용 기준점' : ''}`;
  }
  function renderTimeline() {
    const labels = state.labels?.frames || [];
    $('annotation-count').textContent = `직접 입력 ${labels.filter(f => f.manual_keyframe).length.toLocaleString()} · 보간 ${labels.filter(f => f.pose_source === 'interpolated').length.toLocaleString()} · 사용 ${labels.filter(frameSceneUse).length.toLocaleString()} 프레임`;
    const mark = $('timeline-marks'), rect = mark.getBoundingClientRect(), ratio = window.devicePixelRatio || 1;
    mark.width = Math.max(1, Math.round(rect.width * ratio)); mark.height = Math.max(1, Math.round(rect.height * ratio));
    const c = mark.getContext('2d'); c.scale(ratio, ratio); c.clearRect(0, 0, rect.width, rect.height);
    for (let i = 0; i < labels.length; i++) {
      if (!labels[i].pose) continue;
      c.fillStyle = COLORS[labels[i].pose_source] || '#687b8d';
      const x = i / Math.max(1, labels.length - 1) * (rect.width - 2);
      c.fillRect(x, labels[i].manual_keyframe ? 0 : 4, labels[i].manual_keyframe ? 3 : 1, labels[i].manual_keyframe ? 7 : 3);
    }
    const use = $('timeline-use'), useRect = use.getBoundingClientRect();
    use.width = Math.max(1, Math.round(useRect.width * ratio)); use.height = Math.max(1, Math.round(useRect.height * ratio));
    const u = use.getContext('2d'); u.scale(ratio, ratio); u.clearRect(0, 0, useRect.width, useRect.height);
    const step = useRect.width / Math.max(1, labels.length - 1);
    for (let i = 0; i < labels.length; i++) {
      const left = labels.length === 1 ? 0 : Math.max(0, (i - .5) * step);
      const right = labels.length === 1 ? useRect.width : Math.min(useRect.width, (i + .5) * step);
      u.fillStyle = frameSceneUse(labels[i]) ? '#5bd4bf' : '#3b4855';
      u.fillRect(left, 2, Math.max(1, right - left), 5);
    }
    for (let i = 0; i < labels.length; i++) {
      if (!labels[i].scene_use_keyframe) continue;
      u.fillStyle = '#e9f6f3'; u.fillRect(Math.min(useRect.width - 1, i * step), 0, 1, useRect.height);
    }
    use.setAttribute('aria-label', `시나리오 사용 ${labels.filter(frameSceneUse).length} / ${labels.length} 프레임. 초록색은 사용, 회색은 미사용, 흰 눈금은 사용 기준점입니다.`);
  }
  function setMode(mode) {
    if (state.drag) return;
    stopPlayback();
    state.mode = mode;
    document.querySelectorAll('.mode').forEach(button => { const active = button.dataset.mode === mode; button.classList.toggle('active', active); button.setAttribute('aria-pressed', String(active)); });
    $('map-hint').textContent = { position: '지도 클릭 → 위치 입력 · 중심점 드래그 → 위치 조정', heading: '포인트 바깥 고리를 드래그 → 전방 방향 조정', pan: '지도 드래그 → 화면 이동 · 휠 / + − → 확대·축소' }[mode];
    canvas.style.cursor = mode === 'pan' ? 'grab' : mode === 'heading' ? 'crosshair' : 'crosshair';
    scheduleDraw();
  }
  function resizeCanvas(element) {
    const rect = element.getBoundingClientRect(), ratio = window.devicePixelRatio || 1;
    const width = Math.max(1, Math.round(rect.width * ratio)), height = Math.max(1, Math.round(rect.height * ratio));
    if (element.width !== width || element.height !== height) { element.width = width; element.height = height; }
    return { width: rect.width, height: rect.height, ratio };
  }
  function scheduleDraw() { if (!drawScheduled) { drawScheduled = true; requestAnimationFrame(() => { drawScheduled = false; drawMap(); }); } }
  function fitMap() {
    if (!state.dataset) return;
    const [left, top, right, bottom] = state.dataset.satellite.bounds_world;
    state.map.x = (left + right) / 2; state.map.y = (top + bottom) / 2;
    state.map.scale = Math.min((state.map.width || 500) / (right - left), (state.map.height || 500) / (bottom - top)) * .94;
    scheduleDraw();
  }
  function zoom(factor, x = state.map.width / 2, y = state.map.height / 2) {
    if (!state.map.ready) return;
    const before = screenToWorld(x, y);
    state.map.scale = Math.max(.005, Math.min(10, state.map.scale * factor));
    const after = screenToWorld(x, y);
    state.map.x += before[0] - after[0]; state.map.y += before[1] - after[1]; scheduleDraw();
  }
  function imageURL(path) { return `/data/${path.replace(/^\/+/, '')}`; }
  function drawWorldImage(c, image, bounds, transform) {
    const p = transform(bounds[0], bounds[1]); const q = transform(bounds[2], bounds[3]);
    c.drawImage(image, p[0], p[1], q[0] - p[0], q[1] - p[1]);
  }
  function patchImageSource(patch) {
    if (patch.image_url !== undefined) {
      try { const url = new URL(patch.image_url); return url.protocol === 'https:' ? url.href : null; }
      catch (_) { return null; }
    }
    return typeof patch.image === 'string' && patch.image ? imageURL(patch.image) : null;
  }
  function validPatchBounds(bounds) {
    return Array.isArray(bounds) && bounds.length === 4 && bounds.every(Number.isFinite) && bounds[2] > bounds[0] && bounds[3] > bounds[1];
  }
  function patchTiles(patch) {
    return (Array.isArray(patch.tiles) ? patch.tiles : []).filter(tile =>
      ['overview', 'detail'].includes(tile.level) && typeof tile.image_url === 'string' && patchImageSource(tile) && validPatchBounds(tile.bounds_world));
  }
  function patchResources(patch) { const tiles = patchTiles(patch); return tiles.length ? tiles : patchImageSource(patch) ? [patch] : []; }
  function scenePatches() {
    if (!state.scene) return [];
    return (state.dataset?.satellite?.patches || []).filter(patch =>
      Array.isArray(patch.scene_ids) && patch.scene_ids.includes(state.scene.id) &&
      patchResources(patch).length && validPatchBounds(patch.bounds_world));
  }
  function patchesEnabled() { return !!state.scene && state.patchEnabledByScene.get(state.scene.id) !== false; }
  function patchEntry(patch) {
    const source = patchImageSource(patch);
    let entry = state.patchCache.get(source);
    if (!entry) { entry = { image: null, loaded: false, failed: false, loading: false }; state.patchCache.set(source, entry); }
    if (!entry.loaded && !entry.failed && !entry.loading && state.patchPending < 8) {
      const image = new Image(); entry.image = image; entry.loading = true; state.patchPending++;
      const complete = failed => { entry.loading = false; entry.failed = failed; entry.loaded = !failed; state.patchPending--; renderPatchControls(); scheduleDraw(); };
      image.onload = () => complete(false);
      image.onerror = () => complete(true);
      image.src = source;
    }
    return entry;
  }
  function patchStatus(patch) {
    const resources = patchResources(patch);
    const entries = resources.map(resource => state.patchCache.get(patchImageSource(resource))).filter(Boolean);
    const loaded = entries.filter(entry => entry.loaded).length, failed = entries.filter(entry => entry.failed).length;
    return { total: resources.length, requested: entries.length, loaded, failed, pending: entries.length - loaded - failed, allFailed: entries.length > 0 && failed === entries.length };
  }
  function renderPatchControls() {
    const patches = scenePatches(), enabled = patchesEnabled();
    $('imagery-patch-control').hidden = !patches.length;
    $('imagery-patch-enabled').checked = enabled;
    const credits = $('imagery-patch-credit'); credits.replaceChildren();
    if (!patches.length || !enabled) { credits.hidden = true; return; }
    for (const patch of patches) {
      const resources = patchResources(patch);
      for (const resource of resources.filter(resource => resource === patch || resource.level === 'overview')) patchEntry(resource);
      const status = patchStatus(patch);
      const line = document.createElement('span');
      if (status.allFailed) {
        line.className = 'imagery-patch-error';
        line.textContent = '최근 위성 패치를 불러오지 못해 기존 지도를 표시합니다.';
      } else if (!status.loaded) {
        line.textContent = '최근 위성 패치 불러오는 중…';
      } else {
        const source = patch.source || '위성 패치';
        const label = `촬영 ${patch.acquisition_date || '날짜 미확인'}${patch.verified_at ? ` · 출처 확인 ${patch.verified_at}` : ''} · ${source}`;
        if (typeof patch.source_url === 'string' && /^https?:\/\//i.test(patch.source_url)) {
          const link = document.createElement('a'); link.href = patch.source_url; link.target = '_blank'; link.rel = 'noopener noreferrer'; link.textContent = label; if (patch.verified_at) link.title = '촬영일은 출처 확인일 기준입니다. 제공자 영상이 갱신될 수 있습니다.'; line.append(link);
        } else line.textContent = label;
        const attribution = document.createElement('span'); attribution.className = 'imagery-patch-attribution'; attribution.textContent = [patch.attribution, 'Powered by Esri'].filter(Boolean).join(' · '); line.append(attribution);
      }
      credits.append(line);
    }
    credits.hidden = false;
  }
  function drawPatches(c, transform, small = false) {
    if (!patchesEnabled()) return;
    const a = screenToWorld(0, 0), b = screenToWorld(state.map.width, state.map.height);
    const overlaps = (bounds, other) => bounds[2] > other[0] && bounds[0] < other[2] && bounds[3] > other[1] && bounds[1] < other[3];
    for (const patch of scenePatches()) {
      const bounds = patch.bounds_world, p = transform(bounds[0], bounds[1]), q = transform(bounds[2], bounds[3]);
      c.save(); c.beginPath(); c.rect(p[0], p[1], q[0] - p[0], q[1] - p[1]); c.clip();
      const resources = patchResources(patch);
      const selected = resources.filter(resource => resource === patch || resource.level === 'overview' ||
        !small && state.map.scale >= .19 && overlaps(resource.bounds_world, [...a, ...b]) && overlaps(resource.bounds_world, bounds));
      selected.sort((left, right) => Number(left.level === 'detail') - Number(right.level === 'detail'));
      for (const resource of selected) {
        const entry = patchEntry(resource);
        if (entry.loaded) drawWorldImage(c, entry.image, resource.bounds_world, transform);
      }
      c.restore();
    }
  }
  function drawMap() {
    const size = resizeCanvas(canvas); state.map.width = size.width; state.map.height = size.height;
    ctx.setTransform(size.ratio, 0, 0, size.ratio, 0, 0); ctx.clearRect(0, 0, size.width, size.height);
    ctx.fillStyle = '#0c1822'; ctx.fillRect(0, 0, size.width, size.height);
    if (!state.mapImage || !state.dataset) return;
    drawWorldImage(ctx, state.mapImage, state.dataset.satellite.bounds_world, worldToScreen);
    drawTiles(); drawPatches(ctx, worldToScreen); drawPaths(ctx, worldToScreen, false); drawCurrentPose(ctx);
    drawOverview();
    const pose = currentPose(); const lat = pose ? pose[0] : unproject(state.map.x, state.map.y)[0];
    const metersPerPixel = Math.cos(lat * Math.PI / 180) * 2 * Math.PI * 6378137 / WORLD / state.map.scale;
    const target = metersPerPixel * 100;
    const base = 10 ** Math.floor(Math.log10(Math.max(.001, target)));
    const distance = [1, 2, 5, 10].map(n => n * base).find(n => n >= target) || base * 10;
    $('map-scale').textContent = distance >= 1000 ? `${distance / 1000} km` : `${distance} m`;
    $('map-scale').style.width = `${distance / metersPerPixel}px`;
  }
  function drawTiles() {
    if (state.map.scale < .19 || !state.dataset.satellite.tiles) { state.tileQueue = []; return; }
    const a = screenToWorld(0, 0), b = screenToWorld(state.map.width, state.map.height);
    const visible = state.dataset.satellite.tiles.filter(tile => { const t = tile.bounds_world; return t[2] >= a[0] && t[0] <= b[0] && t[3] >= a[1] && t[1] <= b[1]; });
    const visibleKeys = new Set(visible.map(t => t.image));
    state.tileQueue = visible.filter(tile => !state.tileCache.has(tile.image));
    for (const tile of visible) { const entry = state.tileCache.get(tile.image); if (entry?.loaded) { entry.used = Date.now(); drawWorldImage(ctx, entry.image, tile.bounds_world, worldToScreen); } }
    if (state.tileCache.size > 180) {
      const old = [...state.tileCache.entries()].filter(([key, entry]) => !visibleKeys.has(key) && !entry.loading).sort((a, b) => a[1].used - b[1].used);
      while (state.tileCache.size > 150 && old.length) state.tileCache.delete(old.shift()[0]);
    }
    pumpTiles();
  }
  function pumpTiles() {
    while (state.tilePending < 8 && state.tileQueue.length) {
      const tile = state.tileQueue.shift(); if (state.tileCache.has(tile.image)) continue;
      const image = new Image(); const entry = { image, loading: true, loaded: false, used: Date.now() };
      state.tileCache.set(tile.image, entry); state.tilePending++;
      image.onload = () => { entry.loading = false; entry.loaded = true; state.tilePending--; scheduleDraw(); pumpTiles(); };
      image.onerror = () => { entry.loading = false; state.tilePending--; pumpTiles(); };
      image.src = imageURL(tile.image);
    }
  }
  function drawPaths(c, transform, small) {
    const frames = state.labels?.frames;
    if (!frames) return;
    c.save();
    let previous = null;
    const points = [];
    c.lineCap = 'round';
    c.lineJoin = 'round';
    for (let i = 0; i < frames.length; i++) {
      const label = frames[i];
      if (!label.pose) { previous = null; continue; }
      const p = transform(...project(label.pose));
      if (previous) {
        c.beginPath(); c.moveTo(...previous); c.lineTo(...p);
        if (!small) { c.lineWidth = 5.5; c.strokeStyle = '#14202dcc'; c.stroke(); }
        c.lineWidth = small ? 1.5 : 3.5;
        c.strokeStyle = `${COLORS[label.pose_source] || '#7894ae'}d9`; c.stroke();
      }
      if (!small && (label.manual_keyframe || label.pose_source === 'interpolated')) points.push({ p, label, current: i === state.index });
      previous = p;
    }
    for (const { p, label, current } of points) {
      const manual = label.manual_keyframe;
      const radius = manual ? (current ? 8 : 6) : (current ? 6 : 4);
      c.beginPath(); c.arc(p[0], p[1], radius, 0, Math.PI * 2);
      c.fillStyle = manual ? COLORS.manual : COLORS.interpolated; c.fill();
      c.lineWidth = 2; c.strokeStyle = '#14202d'; c.stroke();
    }
    c.restore();
  }
  function drawCurrentPose(c) {
    const pose = currentPose(); if (!pose) return;
    const p = worldToScreen(...project(pose));
    const color = state.dirty ? COLORS.manual : COLORS[frameLabel()?.pose_source] || '#dce5ee';
    const radians = pose[2] * Math.PI / 180;
    const unit = [Math.sin(radians), -Math.cos(radians)];
    c.save(); c.translate(p[0], p[1]);
    c.beginPath(); c.arc(0, 0, 35, 0, Math.PI * 2); c.lineWidth = state.mode === 'heading' ? 9 : 2;
    c.strokeStyle = state.mode === 'heading' ? '#ffca735e' : '#ffffff75'; c.stroke();
    c.beginPath(); c.arc(0, 0, 35, 0, Math.PI * 2); c.lineWidth = 1; c.strokeStyle = color; c.stroke();
    c.beginPath(); c.moveTo(unit[0] * 7, unit[1] * 7); c.lineTo(unit[0] * 50, unit[1] * 50); c.strokeStyle = '#07121c'; c.lineWidth = 6; c.stroke(); c.strokeStyle = color; c.lineWidth = 3; c.stroke();
    c.save(); c.translate(unit[0] * 51, unit[1] * 51); c.rotate(radians); c.beginPath(); c.moveTo(0, -6); c.lineTo(-6, 6); c.lineTo(6, 6); c.closePath(); c.fillStyle = color; c.fill(); c.restore();
    c.beginPath(); c.arc(0, 0, state.mode === 'position' ? 10 : 7, 0, Math.PI * 2); c.fillStyle = color; c.fill(); c.lineWidth = 3; c.strokeStyle = '#071421'; c.stroke();
    c.beginPath(); c.arc(0, 0, 2, 0, Math.PI * 2); c.fillStyle = '#14222f'; c.fill();
    c.font = '11px -apple-system, sans-serif'; c.textAlign = 'center'; c.fillStyle = '#0c1722e8'; c.fillRect(-31, 63, 62, 22); c.fillStyle = color; c.fillText(`${normalizeHeading(pose[2]).toFixed(1)}°`, 0, 78);
    c.restore();
  }
  function overviewTransform() {
    const b = state.dataset.satellite.bounds_world; const size = overview.getBoundingClientRect();
    const scale = Math.min(size.width / (b[2] - b[0]), size.height / (b[3] - b[1]));
    return { scale, x: (size.width - (b[2] - b[0]) * scale) / 2, y: (size.height - (b[3] - b[1]) * scale) / 2 };
  }
  function drawOverview() {
    const size = resizeCanvas(overview), c = overviewCtx, t = overviewTransform(), bounds = state.dataset.satellite.bounds_world;
    c.setTransform(size.ratio, 0, 0, size.ratio, 0, 0); c.clearRect(0, 0, size.width, size.height);
    const transform = (x, y) => [(x - bounds[0]) * t.scale + t.x, (y - bounds[1]) * t.scale + t.y];
    drawWorldImage(c, state.mapImage, bounds, transform); drawPatches(c, transform, true); drawPaths(c, transform, true);
    const a = transform(...screenToWorld(0, 0)), b = transform(...screenToWorld(state.map.width, state.map.height));
    c.fillStyle = '#5bd4bf22'; c.fillRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
    c.strokeStyle = '#a4f6df'; c.lineWidth = 1.5; c.strokeRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
    const pose = currentPose(); if (pose) { const p = transform(...project(pose)); c.fillStyle = '#ffca73'; c.beginPath(); c.arc(p[0], p[1], 3, 0, Math.PI * 2); c.fill(); }
  }
  const pointerPosition = event => { const rect = canvas.getBoundingClientRect(); return [event.clientX - rect.left, event.clientY - rect.top]; };
  canvas.addEventListener('pointerdown', event => {
    if (event.button !== 0 || !state.map.ready || !idle() || state.saving || state.drag) return;
    if (state.mode !== 'pan' && !event.shiftKey && !state.imageReady) return;
    const p = pointerPosition(event), pose = currentPose();
    const center = pose ? worldToScreen(...project(pose)) : null;
    const distance = center ? Math.hypot(p[0] - center[0], p[1] - center[1]) : Infinity;
    let kind;
    if (state.mode === 'pan' || event.shiftKey) kind = 'pan';
    else if (state.mode === 'heading') {
      if (!pose || distance < 24 || distance > 48) { $('map-hint').textContent = pose ? '방향은 포인트 바깥 고리를 잡고 드래그하세요' : '먼저 위치 모드에서 위치를 입력하세요'; return; }
      kind = 'heading';
    } else {
      if (pose && distance >= 23 && distance <= 48) { $('map-hint').textContent = '방향을 바꾸려면 방향 모드(H)를 선택하세요'; return; }
      kind = distance <= 17 ? 'position' : 'new';
    }
    stopPlayback();
    state.drag = { kind, start: p, last: p, moved: false, origin: [state.map.x, state.map.y], pose: pose ? [...pose] : null, dirtyBefore: state.dirty, draftBefore: state.draft ? [...state.draft] : null };
    canvas.setPointerCapture(event.pointerId); canvas.style.cursor = kind === 'pan' ? 'grabbing' : 'crosshair'; updateControls(); event.preventDefault();
  });
  canvas.addEventListener('pointermove', event => {
    const drag = state.drag; if (!drag) return;
    const p = pointerPosition(event); drag.last = p;
    if (Math.hypot(p[0] - drag.start[0], p[1] - drag.start[1]) > 3) drag.moved = true;
    if (drag.kind === 'pan') { state.map.x = drag.origin[0] - (p[0] - drag.start[0]) / state.map.scale; state.map.y = drag.origin[1] - (p[1] - drag.start[1]) / state.map.scale; scheduleDraw(); }
    else if (drag.kind === 'position' && drag.moved) {
      const origin = project(drag.pose); editPose(unproject(origin[0] + (p[0] - drag.start[0]) / state.map.scale, origin[1] + (p[1] - drag.start[1]) / state.map.scale, drag.pose[2]));
    } else if (drag.kind === 'heading') {
      const center = worldToScreen(...project(drag.pose));
      if (Math.hypot(p[0] - center[0], p[1] - center[1]) > 5) editPose([drag.pose[0], drag.pose[1], Math.atan2(p[0] - center[0], -(p[1] - center[1])) * 180 / Math.PI]);
    }
  });
  async function endDrag(event, cancelled = false) {
    const drag = state.drag; if (!drag) return;
    state.drag = null; if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
    if (cancelled) { state.dirty = drag.dirtyBefore; state.draft = drag.draftBefore; renderPose(); saveStatus(state.dirty ? '수정 중' : '✓ 저장됨', state.dirty ? 'saving' : 'saved'); }
    else {
      if (drag.kind === 'new' && !drag.moved) editPose(unproject(...screenToWorld(...pointerPosition(event)), drag.pose?.[2] || 0));
      if (state.dirty) await flushEdit();
    }
    canvas.style.cursor = state.mode === 'pan' ? 'grab' : 'crosshair'; updateControls();
  }
  canvas.addEventListener('pointerup', event => endDrag(event));
  canvas.addEventListener('pointercancel', event => endDrag(event, true));
  canvas.addEventListener('wheel', event => { event.preventDefault(); if (!state.drag) zoom(Math.exp(-Math.sign(event.deltaY) * .18), ...pointerPosition(event)); }, { passive: false });
  overview.addEventListener('pointerdown', event => {
    if (!state.map.ready || state.drag) return;
    const rect = overview.getBoundingClientRect(), t = overviewTransform(), b = state.dataset.satellite.bounds_world;
    state.map.x = Math.max(b[0], Math.min(b[2], (event.clientX - rect.left - t.x) / t.scale + b[0]));
    state.map.y = Math.max(b[1], Math.min(b[3], (event.clientY - rect.top - t.y) / t.scale + b[1])); scheduleDraw();
  });
  $('scene-search').addEventListener('input', renderSceneList);
  $('imagery-patch-enabled').addEventListener('change', event => {
    if (!state.scene || !scenePatches().length) return;
    state.patchEnabledByScene.set(state.scene.id, event.target.checked);
    renderPatchControls(); scheduleDraw();
  });
  document.querySelectorAll('.mode').forEach(button => button.addEventListener('click', () => setMode(button.dataset.mode)));
  $('zoom-in').addEventListener('click', () => zoom(1.5)); $('zoom-out').addEventListener('click', () => zoom(1 / 1.5)); $('fit-map').addEventListener('click', fitMap);
  $('center-pose').addEventListener('click', () => { const pose = currentPose(); if (!pose) return; [state.map.x, state.map.y] = project(pose); scheduleDraw(); });
  $('prev-frame').addEventListener('click', () => navigateFrame(state.index - 1)); $('next-frame').addEventListener('click', () => navigateFrame(state.index + 1));
  $('frame-slider').addEventListener('change', event => navigateFrame(Number(event.target.value)));
  $('play-forward').addEventListener('click', () => play(1)); $('play-reverse').addEventListener('click', () => play(-1));
  $('playback-speed').addEventListener('change', schedulePlayback);
  $('undo').addEventListener('click', () => mutate('/api/undo'));
  $('interpolate').addEventListener('click', () => mutate('/api/interpolate'));
  $('scene-use').addEventListener('change', event => setSceneUse(event.target.checked));
  $('apply-pose').addEventListener('click', async () => {
    if (!idle() || state.saving || state.drag || !state.imageReady) return;
    const values = ['latitude', 'longitude', 'heading'].map(id => $(id).value.trim());
    const pose = values.map(Number);
    if (values.some(v => v === '') || !pose.every(Number.isFinite) || Math.abs(pose[0]) > 85.05112878 || Math.abs(pose[1]) > 180) { notice('위도(-85.0511~85.0511), 경도(-180~180), 방향각을 숫자로 입력하세요.'); return; }
    stopPlayback(); editPose(pose); await flushEdit();
  });
  $('retry-save').addEventListener('click', flushEdit);
  ['latitude', 'longitude', 'heading'].forEach(id => $(id).addEventListener('focus', stopPlayback));
  $('help-button').addEventListener('click', () => $('help-dialog').showModal()); $('close-help').addEventListener('click', () => $('help-dialog').close());
  document.addEventListener('keydown', event => {
    const key = event.key.toLowerCase();
    const sceneUseShortcut = event.code === 'KeyD' || key === 'd';
    const modeShortcut = event.code === 'KeyC' || key === 'c';
    const interpolationShortcut = event.code === 'KeyV' || key === 'v';
    if (sceneUseShortcut || modeShortcut || interpolationShortcut) {
      if (event.repeat || event.ctrlKey || event.metaKey || event.altKey || $('help-dialog').open || event.target.isContentEditable || event.target.closest('textarea,select,input:not([type="checkbox"]):not([type="range"])')) return;
      event.preventDefault();
      if (sceneUseShortcut) {
        if (!$('scene-use').disabled && state.labels) setSceneUse(!currentSceneUse());
      } else if (interpolationShortcut) {
        if (!$('interpolate').disabled) mutate('/api/interpolate');
      } else {
        const modes = ['position', 'heading', 'pan'];
        setMode(modes[(modes.indexOf(state.mode) + 1) % modes.length]);
      }
      return;
    }
    if (event.target.closest('input,select,textarea') || $('help-dialog').open) return;
    if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 'z') { event.preventDefault(); mutate('/api/undo'); return; }
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    if (event.key === 'ArrowLeft') { event.preventDefault(); navigateFrame(state.index - 1); }
    else if (event.key === 'ArrowRight') { event.preventDefault(); navigateFrame(state.index + 1); }
    else if (event.code === 'Space') { event.preventDefault(); state.playback ? stopPlayback() : play(1); }
    else if (event.key.toLowerCase() === 'p') setMode('position');
    else if (event.key.toLowerCase() === 'h') setMode('heading');
    else if (event.key.toLowerCase() === 'm') setMode('pan');
    else if (event.key.toLowerCase() === 'i') mutate('/api/interpolate');
    else if (event.key === '+' || event.key === '=') zoom(1.5);
    else if (event.key === '-') zoom(1 / 1.5);
  });
  window.addEventListener('beforeunload', event => { if (state.dirty || state.saving || state.mutation) { event.preventDefault(); event.returnValue = ''; } });
  new ResizeObserver(() => { scheduleDraw(); renderTimeline(); }).observe($('map-stage'));
  window.poseEditor = {
    getState: () => ({ scene: state.scene, sceneId: state.scene?.id, index: state.index, frameIndex: state.index, frame: state.frames[state.index], labels: state.labels, currentPose: currentPose(), dirty: state.dirty, draft: state.draft, saving: !!state.saving, loading: state.loading, loaded: !!state.scene && !state.loading && state.imageReady, imageLoading: state.imageLoading, mode: state.mode, playback: state.playback, map: { ...state.map, centerX: state.map.x, centerY: state.map.y }, patches: { enabled: !!scenePatches().length && patchesEnabled(), activeIds: scenePatches().map(patch => patch.id), loadedIds: scenePatches().filter(patch => patchStatus(patch).loaded > 0).map(patch => patch.id), failedIds: scenePatches().filter(patch => patchStatus(patch).allFailed).map(patch => patch.id), tiles: scenePatches().map(patch => ({ id: patch.id, ...patchStatus(patch) })), pendingRequests: state.patchPending } }),
    project, unproject, worldToScreen, screenToWorld,
  };
  async function initialize() {
    try {
      state.dataset = await request('/api/dataset');
      if (!state.dataset.scenes?.length || !state.dataset.satellite?.bounds_world) throw new Error('준비된 구간 또는 위성 지도 정보가 없습니다. 데이터 준비 명령을 먼저 실행하세요.');
      renderSceneList();
      const image = new Image();
      image.onload = () => { state.mapImage = image; state.map.ready = true; $('map-loading').hidden = true; fitMap(); if (currentPose() && $('follow-pose').checked) { [state.map.x, state.map.y] = project(currentPose()); scheduleDraw(); } };
      image.onerror = () => { $('map-loading').textContent = '위성 지도 파일을 읽을 수 없습니다'; notice('오프라인 위성 지도를 불러오지 못했습니다. 데이터 준비 경로를 확인하세요.'); };
      image.src = imageURL(state.dataset.satellite.image);
      await loadScene(state.dataset.scenes[0].id);
    } catch (error) { state.loading = false; notice(error.message); saveStatus('연결 실패', 'error'); updateControls(); $('camera-loading').textContent = '데이터를 불러올 수 없습니다'; }
  }
  initialize();
})();
