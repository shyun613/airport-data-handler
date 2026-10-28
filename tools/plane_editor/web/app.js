/* Aircraft annotation UI. Browser navigation never silently discards a failed edit. */
(() => {
  'use strict';
  const $ = id => document.getElementById(id), WORLD = 256 * 2 ** 19;
  const clientId = globalThis.crypto?.randomUUID?.() || `plane-${Date.now()}-${Math.random().toString(36).slice(2)}`;
  const state = {dataset:null,scene:null,frames:[],labels:null,index:0,loading:true,busy:false,pending:null,
    readOnly:false,selected:null,reuse:null,mode:'point',imageReady:false,mapImage:null,timer:null,drag:null,
    map:{x:0,y:0,scale:.3,width:0,height:0,ready:false},tileCache:new Map(),tileQueue:[],tilePending:0,
    patchCache:new Map(),patchEnabledByScene:new Map(),patchPending:0,generation:0};
  const canvas=$('map-canvas'),ctx=canvas.getContext('2d'),overview=$('overview-canvas'),overviewCtx=overview.getContext('2d');
  const camera=$('camera-canvas'),cameraCtx=camera.getContext('2d'); let scheduled=false;
  const project = point => [(point[1]+180)/360*WORLD,(1-Math.asinh(Math.tan(Math.max(-85.05112878,Math.min(85.05112878,point[0]))*Math.PI/180))/Math.PI)/2*WORLD];
  const unproject = (x,y) => [Math.atan(Math.sinh(Math.PI*(1-2*y/WORLD)))*180/Math.PI,x/WORLD*360-180];
  const currentFrame=()=>state.frames[state.index];
  const currentPoints=()=>state.pending?.points || state.labels?.frames[state.index]?.points || [];
  const worldToScreen=(x,y)=>[(x-state.map.x)*state.map.scale+state.map.width/2,(y-state.map.y)*state.map.scale+state.map.height/2];
  const screenToWorld=(x,y)=>[(x-state.map.width/2)/state.map.scale+state.map.x,(y-state.map.height/2)/state.map.scale+state.map.y];
  const color=id=>`hsl(${(id*137.508)%360} 76% 64%)`;
  function notice(message=''){$('notice').textContent=message;$('notice').hidden=!message;}
  function saveStatus(text,type=''){$('save-status').textContent=text;$('save-status').className=`save-status ${type}`;}
  async function request(url,body){
    let response;try{response=await fetch(url,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});}
    catch(_){throw new Error('서버 연결 실패. 변경 내용은 화면에 유지됩니다.');}
    let data;try{data=await response.json();}catch(_){throw new Error(`서버 응답 오류 (${response.status})`);}
    if(!response.ok)throw new Error(data.error||`요청 실패 (${response.status})`);return data;
  }
  function updateControls(){
    const locked=state.loading||state.busy||!!state.drag||!state.scene;
    for(const id of ['new-plane','delete-plane','reuse-plane','interpolate','undo','selected-plane','reuse-id'])$(id).disabled=locked||state.readOnly||!!state.pending;
    $('delete-plane').disabled=locked||state.readOnly||!currentPoints().some(p=>p.id===state.selected)||!!state.pending;
    $('prev-frame').disabled=locked||state.index===0;$('next-frame').disabled=locked||state.index>=state.frames.length-1;
    $('frame-slider').disabled=locked;$('play-forward').disabled=locked;$('readonly').disabled=state.busy;
    for(const id of ['export-bundle','export-planes','export-state']){$(id).setAttribute('aria-disabled',String(locked||!!state.pending));}
    $('readonly').disabled=state.busy||!!state.drag;
    $('retry-save').hidden=!state.pending;$('readonly').textContent=state.readOnly?'R · 읽기 전용':'R · 편집 모드';
    $('readonly').classList.toggle('readonly-active',state.readOnly);
    $('point-mode').classList.toggle('active',state.mode==='point');$('pan-mode').classList.toggle('active',state.mode==='pan');
    $('map-hint').textContent=state.readOnly?'읽기 전용 · 지도를 드래그해 이동':state.reuse!==null?`ID ${state.reuse} 재사용 · 지도에서 위치를 클릭하세요`:state.mode==='pan'?'드래그 → 지도 이동':'지도 클릭 → 비행기 추가 · 점 드래그 → 이동 · 우클릭 → 삭제';
  }
  function applyLabels(labels){
    if(labels.scene_id!==state.scene.id||labels.frames.length!==state.frames.length)throw new Error('다른 구간의 저장 응답입니다.');
    state.labels=labels;const summary=state.dataset.scenes.find(s=>s.id===state.scene.id);if(summary)summary.annotated_frames=labels.frames.filter(f=>f.points.length).length;renderSceneList();renderPoints();renderTimeline();scheduleDraw();
  }
  async function flush(){
    if(!state.pending)return true;if(state.busy)return false;
    const pending=state.pending;state.busy=true;updateControls();saveStatus('저장 중…','saving');
    try{
      const result=await request(pending.endpoint,{scene_id:state.scene.id,frame_id:currentFrame().id,revision:state.labels.revision,client_id:clientId,...pending.payload});
      state.pending=null;applyLabels(result.labels);
      if(pending.payload.plane_id===undefined&&pending.endpoint==='/api/point'){
        const point=state.labels.frames[state.index].points.find(p=>p.lat===pending.payload.lat&&p.lon===pending.payload.lon);
        if(point)state.selected=point.id;
      }
      state.reuse=null;saveStatus('✓ 저장됨','saved');notice();renderPoints();return true;
    }catch(error){stopPlayback();saveStatus('저장 실패','error');notice(`${error.message} 저장 재시도 후 이동하세요. 충돌이면 새로고침하여 최신 라벨을 확인하세요.`);return false;}
    finally{state.busy=false;updateControls();scheduleDraw();}
  }
  async function mutation(endpoint,payload={},preview=null){
    if(state.loading||state.busy||state.readOnly||state.pending)return false;
    state.pending={endpoint,payload,points:preview};stopPlayback();updateControls();scheduleDraw();return flush();
  }
  function pointUpdate(id,lat,lon){
    const points=structuredClone(currentPoints());let point=points.find(p=>p.id===id);
    if(!point){point={id:id??-1};points.push(point);}
    Object.assign(point,{lat,lon,pixel:null,pixel_override:null,manual_keyframe:true,source:'manual'});
    const payload={lat,lon};if(id!==null&&id!==undefined){payload.plane_id=id;if(state.reuse!==null)payload.reuse=true;}
    return mutation('/api/point',payload,points);
  }
  async function deletePoint(id,currentOnly=false){
    if(id===null)return;await mutation('/api/delete',{plane_id:id,scope:currentOnly||$('delete-current').checked?'current':'forward'},currentPoints().filter(p=>p.id!==id));
    if(!state.pending)state.selected=null;renderPoints();
  }
  async function navigate(index){
    if(state.loading||state.busy||state.drag)return false;index=Math.max(0,Math.min(state.frames.length-1,index));
    if(!await flush())return false;if(index===state.index)return true;
    state.busy=true;updateControls();
    try{
      if(index>state.index&&!state.readOnly){
        const result=await request('/api/carry',{client_id:clientId,scene_id:state.scene.id,revision:state.labels.revision,
          frame_id:currentFrame().id,target_frame_id:state.frames[index].id,view_size_world:[state.map.width/state.map.scale,state.map.height/state.map.scale]});
        applyLabels(result.labels);
      }
      state.index=index;state.reuse=null;showFrame();return true;
    }catch(error){stopPlayback();notice(`프레임 이동 실패: ${error.message}`);return false;}
    finally{state.busy=false;updateControls();}
  }
  async function loadScene(id){
    if(state.busy||state.drag||state.scene?.id===id)return;if(!await flush())return;stopPlayback();state.loading=true;updateControls();
    try{
      const result=await request(`/api/scene?id=${encodeURIComponent(id)}`);
      state.scene=result.scene;state.frames=result.frames;state.index=0;state.selected=null;state.reuse=null;state.labels=result.labels;
      $('scene-title').textContent=state.scene.name;$('source-name').textContent=`${state.scene.source.toUpperCase()} · ${state.frames.length.toLocaleString()} 선택 프레임`;
      $('frame-slider').max=state.frames.length-1;
      $('export-planes').href=`/api/export?scene=${encodeURIComponent(id)}&kind=planes`;
      $('export-state').href=`/api/export?scene=${encodeURIComponent(id)}&kind=state`;
      renderSceneList();renderPatchControls();showFrame();saveStatus('✓ 저장됨','saved');notice();
    }catch(error){notice(error.message);saveStatus('불러오기 실패','error');}
    finally{state.loading=false;updateControls();}
  }
  function showFrame(){
    const frame=currentFrame();if(!frame)return;const generation=++state.generation;state.imageReady=false;$('camera-loading').hidden=false;$('camera-loading').textContent='이미지 불러오는 중…';
    $('camera-image').onload=()=>{if(generation!==state.generation)return;state.imageReady=true;$('camera-loading').hidden=true;drawCamera();updateControls();};
    $('camera-image').onerror=()=>{if(generation!==state.generation)return;notice('카메라 이미지를 읽을 수 없습니다.');$('camera-loading').textContent='이미지 읽기 실패';};
    $('camera-image').src=`/media?scene=${encodeURIComponent(state.scene.id)}&frame=${encodeURIComponent(frame.id)}`;
    $('frame-counter').textContent=`${state.index+1} / ${state.frames.length.toLocaleString()} 프레임`;
    $('source-frame').textContent=`원본 ${frame.source_frame_1based}번`;$('frame-name').textContent=frame.image.split('/').pop();
    $('frame-time').textContent=`+${frame.time_s.toFixed(3)} s`;$('frame-slider').value=state.index;
    $('projection-status').textContent=frame.calibration_available?'자동 카메라 투영':'영상 좌표 수동 지정';
    $('camera-note').textContent=frame.calibration_available?'선택 ID를 영상에서 클릭·드래그하면 자동 투영 대신 수동 영상 좌표를 저장합니다.':'이 카메라는 보정 정보가 없어 자동 투영하지 않습니다. 지도에서 ID를 추가한 뒤 영상에서 클릭해 위치를 지정하세요.';
    $('frame-pose').textContent=`자차 ${frame.pose[0].toFixed(6)}, ${frame.pose[1].toFixed(6)} · ${frame.pose[2].toFixed(1)}°`;
    if($('follow-pose').checked||!state.map.ready){[state.map.x,state.map.y]=project(frame.pose);state.map.ready=true;}
    renderPoints();renderTimeline();scheduleDraw();
  }
  function renderSceneList(){
    const query=$('scene-search').value.toLowerCase(),scroll=$('scene-list').scrollTop;$('scene-list').replaceChildren();
    for(const scene of state.dataset.scenes.filter(s=>s.name.toLowerCase().includes(query))){
      const button=document.createElement('button');button.className=`scene-item ${state.scene?.id===scene.id?'active':''}`;
      const title=document.createElement('strong');title.textContent=scene.name;const info=document.createElement('small');info.textContent=`라벨 ${scene.annotated_frames||0}/${scene.frame_count.toLocaleString()} · ${scene.source}`;button.append(title,info);button.onclick=()=>loadScene(scene.id);$('scene-list').append(button);
    }
    $('scene-count').textContent=state.dataset.scenes.filter(s=>s.name.toLowerCase().includes(query)).length;$('scene-list').scrollTop=scroll;
  }
  function renderPoints(){
    if(!state.labels)return;const points=currentPoints(),selected=$('selected-plane'),reuse=$('reuse-id');selected.replaceChildren(new Option('새 비행기',''));reuse.replaceChildren(new Option('ID 선택',''));
    for(const point of points)selected.add(new Option(`비행기 #${point.id}`,point.id));
    const known=new Map(Object.entries(state.labels.id_last_latlon||{}));for(const row of state.labels.frames)for(const p of row.points)known.set(String(p.id),[p.lat,p.lon]);
    for(const id of [...known.keys()].sort((a,b)=>a-b))reuse.add(new Option(`비행기 #${id}`,id));
    selected.value=points.some(p=>p.id===state.selected)?String(state.selected):'';
    $('annotation-count').textContent=`현재 비행기 ${points.length} · 저장 revision ${state.labels.revision}`;$('point-list').replaceChildren();
    for(const point of points){const row=document.createElement('div');row.className=`point-row ${point.id===state.selected?'selected':''}`;row.style.borderLeftColor=color(point.id);
      row.textContent=`#${point.id}  ${point.lat.toFixed(6)}, ${point.lon.toFixed(6)} · ${point.manual_keyframe?'직접 입력':point.source==='interpolated'?'보간':'유지'} · ${point.pixel?'영상 위치 있음':'영상 위치 없음'}`;
      row.onclick=()=>{state.selected=point.id;state.reuse=null;renderPoints();scheduleDraw();};$('point-list').append(row);}
    drawCamera();updateControls();
  }
  function resizeCanvas(element){const rect=element.getBoundingClientRect(),ratio=devicePixelRatio||1;const width=Math.max(1,rect.width),height=Math.max(1,rect.height);element.width=Math.round(width*ratio);element.height=Math.round(height*ratio);return{width,height,ratio};}
  function renderTimeline(){
    if(!state.labels)return;const c=$('timeline-marks'),size=resizeCanvas(c),x=c.getContext('2d');x.setTransform(size.ratio,0,0,size.ratio,0,0);x.clearRect(0,0,size.width,size.height);
    state.labels.frames.forEach((row,i)=>{if(!row.points.length)return;x.fillStyle=row.points.some(p=>p.manual_keyframe)?'#ffc772':'#5bd4bf';x.fillRect(i/Math.max(1,state.frames.length-1)*size.width,0,Math.max(2,size.width/state.frames.length),size.height);});
  }
  function scheduleDraw(){if(scheduled)return;scheduled=true;requestAnimationFrame(()=>{scheduled=false;drawMap();drawCamera();});}
  function cameraTransform(){const frame=currentFrame();if(!frame)return null;const w=camera.clientWidth,h=camera.clientHeight,[iw,ih]=frame.image_size;const scale=Math.min(w/iw,h/ih);return{scale,x:(w-iw*scale)/2,y:(h-ih*scale)/2,width:iw,height:ih};}
  function drawCamera(){
    const size=resizeCanvas(camera);cameraCtx.setTransform(size.ratio,0,0,size.ratio,0,0);cameraCtx.clearRect(0,0,size.width,size.height);if(!state.imageReady)return;const tf=cameraTransform();
    for(const point of currentPoints()){const uv=point.pixel_override||point.pixel;if(!uv)continue;const x=tf.x+uv[0]*tf.scale,y=tf.y+uv[1]*tf.scale;
      if(x<tf.x||x>tf.x+tf.width*tf.scale||y<tf.y||y>tf.y+tf.height*tf.scale)continue;
      cameraCtx.fillStyle=color(point.id);cameraCtx.strokeStyle='white';cameraCtx.lineWidth=point.id===state.selected?3:1.5;cameraCtx.beginPath();cameraCtx.arc(x,y,point.id===state.selected?8:6,0,Math.PI*2);cameraCtx.fill();cameraCtx.stroke();cameraCtx.font='bold 13px sans-serif';cameraCtx.fillText(`#${point.id}`,x+10,y-8);}
  }
  function fitMap(){if(!state.dataset)return;const b=state.dataset.satellite.bounds_world;state.map.x=(b[0]+b[2])/2;state.map.y=(b[1]+b[3])/2;state.map.scale=Math.min(canvas.clientWidth/(b[2]-b[0]),canvas.clientHeight/(b[3]-b[1]))*.95;state.map.ready=true;scheduleDraw();}
  function zoom(factor,x=state.map.width/2,y=state.map.height/2){const before=screenToWorld(x,y);state.map.scale=Math.max(.005,Math.min(10,state.map.scale*factor));const after=screenToWorld(x,y);state.map.x+=before[0]-after[0];state.map.y+=before[1]-after[1];scheduleDraw();}
  function drawMap(){
    const size=resizeCanvas(canvas);state.map.width=size.width;state.map.height=size.height;ctx.setTransform(size.ratio,0,0,size.ratio,0,0);ctx.clearRect(0,0,size.width,size.height);ctx.fillStyle='#0c1822';ctx.fillRect(0,0,size.width,size.height);
    if(!state.mapImage)return;drawWorldImage(ctx,state.mapImage,state.dataset.satellite.bounds_world,worldToScreen);drawTiles();drawPatches(ctx,worldToScreen);
    const frame=currentFrame();if(frame){const center=worldToScreen(...project(frame.pose));ctx.fillStyle='#78abf9';ctx.strokeStyle='#06111a';ctx.lineWidth=2;ctx.beginPath();ctx.arc(...center,8,0,2*Math.PI);ctx.fill();ctx.stroke();
      const angle=frame.pose[2]*Math.PI/180;ctx.beginPath();ctx.moveTo(...center);ctx.lineTo(center[0]+Math.sin(angle)*37,center[1]-Math.cos(angle)*37);ctx.strokeStyle='#78abf9';ctx.lineWidth=4;ctx.stroke();
      if(frame.fov?.length===2){ctx.strokeStyle='rgba(125,178,255,.8)';ctx.lineWidth=1.5;ctx.setLineDash([6,5]);for(const p of frame.fov){ctx.beginPath();ctx.moveTo(...center);ctx.lineTo(...worldToScreen(...project(p)));ctx.stroke();}ctx.setLineDash([]);}
      for(const point of currentPoints()){const p=worldToScreen(...project([point.lat,point.lon]));ctx.fillStyle=color(point.id);ctx.strokeStyle=point.id===state.selected?'white':'#071723';ctx.lineWidth=point.id===state.selected?3:2;ctx.beginPath();ctx.arc(...p,point.id===state.selected?9:7,0,Math.PI*2);ctx.fill();ctx.stroke();ctx.font='bold 13px sans-serif';ctx.strokeStyle='#071723';ctx.lineWidth=4;ctx.strokeText(`#${point.id}`,p[0]+11,p[1]-9);ctx.fillText(`#${point.id}`,p[0]+11,p[1]-9);}}
    drawOverview();
  }
  function drawOverview(){
    const size=resizeCanvas(overview);overviewCtx.setTransform(size.ratio,0,0,size.ratio,0,0);overviewCtx.clearRect(0,0,size.width,size.height);if(!state.mapImage)return;overviewCtx.drawImage(state.mapImage,0,0,size.width,size.height);
    const b=state.dataset.satellite.bounds_world,tf=(x,y)=>[(x-b[0])/(b[2]-b[0])*size.width,(y-b[1])/(b[3]-b[1])*size.height];drawPatches(overviewCtx,tf,true);
    if(currentFrame()){const p=tf(...project(currentFrame().pose));overviewCtx.fillStyle='#78abf9';overviewCtx.beginPath();overviewCtx.arc(...p,3.5,0,Math.PI*2);overviewCtx.fill();}
    const a=tf(...screenToWorld(0,0)),z=tf(...screenToWorld(state.map.width,state.map.height));overviewCtx.strokeStyle='white';overviewCtx.lineWidth=1;overviewCtx.strokeRect(a[0],a[1],z[0]-a[0],z[1]-a[1]);
  }
  function stopPlayback(){if(state.timer)clearTimeout(state.timer);state.timer=null;$('play-forward').textContent='▶ 재생';}
  function play(){if(state.timer){stopPlayback();return;}$('play-forward').textContent='Ⅱ 정지';const tick=async()=>{if(state.index>=state.frames.length-1){stopPlayback();return;}if(!await navigate(state.index+1)){stopPlayback();return;}state.timer=setTimeout(tick,1000/Number($('playback-speed').value));};state.timer=setTimeout(tick,0);}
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

  const pointer=(event,element=canvas)=>{const r=element.getBoundingClientRect();return[event.clientX-r.left,event.clientY-r.top];};
  function nearestPoint(position){let found=null,distance=18;for(const point of currentPoints()){const screen=worldToScreen(...project([point.lat,point.lon])),d=Math.hypot(screen[0]-position[0],screen[1]-position[1]);if(d<distance){found=point;distance=d;}}return found;}
  canvas.addEventListener('contextmenu',event=>{event.preventDefault();if(state.readOnly||state.busy||state.pending)return;const point=nearestPoint(pointer(event));if(point)deletePoint(point.id,event.shiftKey);});
  canvas.addEventListener('pointerdown',event=>{
    if(event.button!==0||state.loading||state.busy||state.pending||state.drag)return;const p=pointer(event),point=nearestPoint(p);stopPlayback();
    const kind=state.mode==='pan'||state.readOnly?'pan':point?'point':'new';
    if(point&&kind==='point'){state.selected=point.id;state.reuse=null;renderPoints();}
    state.drag={kind,start:p,last:p,x:state.map.x,y:state.map.y,point:point?structuredClone(point):null,points:structuredClone(currentPoints()),moved:false};canvas.setPointerCapture(event.pointerId);updateControls();event.preventDefault();
  });
  canvas.addEventListener('pointermove',event=>{const d=state.drag;if(!d)return;const p=pointer(event);d.last=p;if(Math.hypot(p[0]-d.start[0],p[1]-d.start[1])>3)d.moved=true;
    if(d.kind==='pan'){state.map.x=d.x-(p[0]-d.start[0])/state.map.scale;state.map.y=d.y-(p[1]-d.start[1])/state.map.scale;scheduleDraw();}
    else if(d.kind==='point'){const ll=unproject(...screenToWorld(...p));const point=state.labels.frames[state.index].points.find(p=>p.id===d.point.id);if(point){point.lat=ll[0];point.lon=ll[1];point.pixel=null;}scheduleDraw();}
  });
  async function endMapDrag(event,cancel=false){const d=state.drag;if(!d)return;state.drag=null;if(canvas.hasPointerCapture(event.pointerId))canvas.releasePointerCapture(event.pointerId);
    if(d.kind==='point'){state.labels.frames[state.index].points=d.points;if(!cancel&&d.moved){const ll=unproject(...screenToWorld(...d.last));await pointUpdate(d.point.id,...ll);}}
    else if(d.kind==='new'&&!cancel&&!d.moved){const ll=unproject(...screenToWorld(...d.last));await pointUpdate(state.reuse,...ll);}scheduleDraw();updateControls();}
  canvas.addEventListener('pointerup',e=>endMapDrag(e));canvas.addEventListener('pointercancel',e=>endMapDrag(e,true));
  canvas.addEventListener('wheel',e=>{e.preventDefault();if(!state.drag)zoom(Math.exp(-Math.sign(e.deltaY)*.18),...pointer(e));},{passive:false});
  let cameraDrag=null;
  camera.addEventListener('pointerdown',event=>{if(event.button!==0||state.readOnly||state.busy||state.pending||state.drag||state.selected===null||!state.imageReady)return;cameraDrag={frame:currentFrame().id,id:state.selected};state.drag={kind:'camera'};camera.setPointerCapture(event.pointerId);updateControls();event.preventDefault();});
  camera.addEventListener('pointerup',event=>{if(!cameraDrag)return;const drag=cameraDrag;cameraDrag=null;state.drag=null;updateControls();if(camera.hasPointerCapture(event.pointerId))camera.releasePointerCapture(event.pointerId);if(drag.frame!==currentFrame().id)return;const p=pointer(event,camera),tf=cameraTransform(),uv=[(p[0]-tf.x)/tf.scale,(p[1]-tf.y)/tf.scale];if(uv[0]<0||uv[0]>=tf.width||uv[1]<0||uv[1]>=tf.height)return;const points=structuredClone(currentPoints());const point=points.find(p=>p.id===drag.id);if(point){point.pixel_override=uv;point.pixel=uv;mutation('/api/point',{plane_id:drag.id,pixel_override:uv},points);}});
  camera.addEventListener('pointercancel',()=>{cameraDrag=null;state.drag=null;updateControls();});
  overview.addEventListener('pointerdown',event=>{const p=pointer(event,overview),b=state.dataset.satellite.bounds_world;state.map.x=b[0]+p[0]/overview.clientWidth*(b[2]-b[0]);state.map.y=b[1]+p[1]/overview.clientHeight*(b[3]-b[1]);scheduleDraw();});
  $('scene-search').oninput=()=>renderSceneList();$('selected-plane').onchange=e=>{state.selected=e.target.value?Number(e.target.value):null;state.reuse=null;renderPoints();scheduleDraw();};
  $('new-plane').onclick=()=>{state.selected=null;state.reuse=null;renderPoints();scheduleDraw();};$('reuse-plane').onclick=()=>{const id=$('reuse-id').value;if(!id)return;state.reuse=Number(id);state.selected=null;state.mode='point';updateControls();};
  $('delete-plane').onclick=()=>deletePoint(state.selected);$('interpolate').onclick=()=>{if(state.selected!==null)mutation('/api/interpolate',{plane_id:state.selected,all:true});else notice('보간할 비행기 ID를 먼저 선택하세요.');};
  $('undo').onclick=()=>mutation('/api/undo');$('retry-save').onclick=()=>flush();$('prev-frame').onclick=()=>{stopPlayback();navigate(state.index-1);};$('next-frame').onclick=()=>{stopPlayback();navigate(state.index+1);};
  $('frame-slider').oninput=e=>{const target=Number(e.target.value);e.target.value=state.index;stopPlayback();navigate(target);};$('play-forward').onclick=play;
  $('point-mode').onclick=()=>{state.mode='point';updateControls();};$('pan-mode').onclick=()=>{state.mode='pan';updateControls();};
  $('zoom-in').onclick=()=>zoom(1.35);$('zoom-out').onclick=()=>zoom(1/1.35);$('fit-map').onclick=fitMap;$('center-pose').onclick=()=>{if(currentFrame()){[state.map.x,state.map.y]=project(currentFrame().pose);scheduleDraw();}};
  $('imagery-patch-enabled').onchange=e=>{state.patchEnabledByScene.set(state.scene.id,e.target.checked);renderPatchControls();scheduleDraw();};
  $('readonly').onclick=async()=>{stopPlayback();if(state.busy||!await flush())return;state.busy=true;updateControls();try{const result=await request('/api/mode',{client_id:clientId,read_only:!state.readOnly});state.readOnly=result.read_only;localStorage.setItem('plane-read-only',String(state.readOnly));notice();}catch(error){notice(error.message);}finally{state.busy=false;updateControls();}};
  for(const [id,kind] of [['export-planes','planes'],['export-state','state'],['export-bundle','bundle']])$(id).onclick=async event=>{event.preventDefault();if(state.busy||!await flush()||!state.scene)return;const query=`scene=${encodeURIComponent(state.scene.id)}`;const url=kind==='bundle'?`/api/export-bundle?${query}&revision=${state.labels.revision}`:`/api/export?${query}&kind=${kind}`;try{const response=await fetch(url);if(!response.ok){const data=await response.json();throw new Error(data.error||'내보내기 실패');}const blob=await response.blob(),link=document.createElement('a');link.href=URL.createObjectURL(blob);link.download=kind==='bundle'?'plane_annotations.zip':kind==='state'?'gt_meta_plane_state.json':'gt_meta_plane.json';link.click();setTimeout(()=>URL.revokeObjectURL(link.href),1000);}catch(error){notice(error.message);}};
  $('help-button').onclick=()=>$('help-dialog').showModal();$('close-help').onclick=()=>$('help-dialog').close();
  document.addEventListener('keydown',event=>{
    if(event.target.matches('input,textarea,select')||$('help-dialog').open||event.repeat)return;
    const key=event.key.toLowerCase();if((event.ctrlKey||event.metaKey)&&key==='z'){event.preventDefault();$('undo').click();return;}
    if(event.ctrlKey||event.metaKey||event.altKey)return;
    if(['arrowleft','arrowright','arrowup','arrowdown',' ','delete','backspace'].includes(key))event.preventDefault();
    if(key==='arrowleft'||key==='arrowright'||key==='arrowup'||key==='arrowdown'){stopPlayback();navigate(state.index+({arrowleft:-1,arrowright:1,arrowup:10,arrowdown:-10}[key]));}
    else if(key==='['||key===']'){const i=state.dataset.scenes.findIndex(s=>s.id===state.scene?.id);const s=state.dataset.scenes[i+(key===']'?1:-1)];if(s)loadScene(s.id);}
    else if(key===' ')play();else if(key==='r')$('readonly').click();else if(key==='v')$('interpolate').click();else if(key==='n')$('new-plane').click();
    else if(key==='delete'||key==='backspace'){if(!state.readOnly)deletePoint(state.selected,event.shiftKey);}else if(key==='p'||key==='m'||key==='c'){state.mode=key==='p'?'point':key==='m'?'pan':state.mode==='pan'?'point':'pan';updateControls();}
    else if(key==='z')$('overview-wrap').hidden=!$('overview-wrap').hidden;else if(key==='+'||key==='=')zoom(1.35);else if(key==='-')zoom(1/1.35);
  });
  window.addEventListener('resize',()=>{scheduleDraw();renderTimeline();});
  window.addEventListener('beforeunload',event=>{if(state.pending||state.busy){event.preventDefault();event.returnValue='';}});
  window.planeEditor={getState:()=>({...state,points:currentPoints(),frame:currentFrame(),loaded:!!state.scene&&!state.loading&&state.imageReady,clientId}),project,unproject,worldToScreen,screenToWorld,navigate,loadScene};
  (async()=>{try{state.dataset=await request('/api/dataset');const result=await request('/api/mode',{client_id:clientId,read_only:localStorage.getItem('plane-read-only')==='true'});state.readOnly=result.read_only;
    $('ego-link').href=`http://${location.hostname.includes(':')?'['+location.hostname+']':location.hostname}:8765`;
    const image=new Image();image.onload=()=>{state.mapImage=image;$('map-loading').hidden=true;scheduleDraw();};image.onerror=()=>notice('위성지도 읽기에 실패했습니다.');image.src=imageURL(state.dataset.satellite.image);
    state.loading=false;renderSceneList();if(state.dataset.scenes[0])await loadScene(state.dataset.scenes[0].id);else notice('표시할 구간이 없습니다.');
  }catch(error){state.loading=false;notice(error.message);saveStatus('연결 실패','error');}})();
})();
