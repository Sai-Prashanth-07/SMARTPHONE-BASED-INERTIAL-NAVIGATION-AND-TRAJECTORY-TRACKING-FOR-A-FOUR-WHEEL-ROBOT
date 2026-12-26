const owner = crypto.randomUUID();
let busy=false, polling=false, current=null;
async function requestBot(action,extra={}){
    const r=await fetch('/api/'+action,{method:'POST',
        headers:{'Content-Type':'application/json','X-Sbot':'1'},
        signal:AbortSignal.timeout(action==='connect'?35000:['stop','cancel','emergency','disconnect'].includes(action)?9000:4000),
        body:JSON.stringify({...extra,owner})});
    const d=await r.json();
    if(!r.ok)throw Error(d.detail||'Backend error');
    return d;
}
const controls=[...document.querySelectorAll('[data-run],[data-op]')];
function show(s){
    current=s;
    showTelemetry(s);
    showAccuracy(s);
    el('mode').textContent=s.emergency?'EMERGENCY STOP':s.latched?'STOPPED · BLUETOOTH FAULT':s.all_controls?'All controls · select one operation at a time':s.bench?'Bench only · wheels raised':s.physical_enabled?'Live mode · pulses locked':'Dry runs only · motors locked';
    el('progress').value=s.progress||0;
    el('robotStatus').textContent=[
        s.state.toUpperCase()+' · '+s.mode+' · '+(s.progress||0)+'%',
        s.reason,
        s.advice,
        s.old_firmware?'ESP32 firmware is the older one, pivot PWM limited to 120. Upload SbotDrive.ino':'',
        s.ignored_m>=.05?'Ignored '+s.ignored_m.toFixed(2)+' m of false travel while turning':'',
        s.feedback_hold?'Waiting for fresh localization · motors disarmed':'',
        s.pivot ? 'Confirmed pivot PWM '+s.pivot : s.configured ? 'Connect to verify PWM' : 'Pivots disabled · no approved PWM',
 'BLE '+(s.connected?'connected':'offline')+' · last write '+(s.last_write||'—'),
        'Action '+(s.phase||'—')+' · leg '+(s.segment||'—'),
        'Heading error '+(s.angle??'—')+'°',
        'Path error '+(s.error??'—')+' m',
        'Requested v, yaw '+(s.command||[]).map(n=>n.toFixed(2)).join(', '),
        s.mode==='live' && s.state==='running' && s.ready &&
            (s.command?.[0]||0)>.05 && (s.diagnostic.position_unchanged_s??0)>=1 &&
            (s.diagnostic.position_speed_mps??0)<.015
            ? 'Phone position unchanged during drive request. Localization may be frozen. Use Stop or physical cutoff if moving.' : ''
    ].filter(Boolean).join('\n');
    for(const b of controls){
        const mode=b.dataset.run, op=b.dataset.op;
        if(['stop','emergency'].includes(op)) continue;
        if(op==='resume'){b.disabled=busy||s.latched||s.state!=='paused'||(!s.ready&&s.mode!=='sim')||!s.ticket||s.plan_id!==storedID;continue}
        if(op==='cancel'){b.disabled=!s.active;continue}
        if(op==='connect'||op==='disconnect'){b.disabled=busy||s.active||s.connecting||(op==='connect'?s.connected&&!s.latched:!s.connected);continue}
        const pulse=['straight','backward','left','right'].includes(mode);
        b.disabled=(pulse && !s.bench) || (mode==='live' && s.bench && !s.all_controls) ||
            (['left','right','live'].includes(mode) && !s.pivot) || busy||s.active||s.latched||
            (mode && !['sim','shadow'].includes(mode)&&(!s.physical_enabled||!s.connected))||
            (['live','shadow'].includes(mode)&&!s.ready)||
            (['live','shadow','sim'].includes(mode)&&(!storedID||storedID!==s.plan_id));
    }
    for(const b of document.querySelectorAll('.panel:nth-child(2) button'))b.disabled=s.active||busy;
    canvas.style.pointerEvents=s.active||busy?'none':'';
}
async function control(op,mode){
    const stop=['stop','emergency'].includes(op);
    if(!stop && busy)return;
    if(mode && !['sim','shadow'].includes(mode) &&
       !confirm(mode==='live' ? (localizationMode==='GPS' ? 'MODE 1: the robot will steer by phone GPS, which can be metres wrong. Expect it to stop early or leave the path. ' : '')+'Start robot? Check phone displacement, heading, clear floor and power cutoff.' : 'Bench '+mode+' pulse. All wheels raised and free, cutoff ready?'))return;
    if(!stop)busy=true;
    try{
        if(mode){actualTrail=[];otherTrail=[];drawingEnabled=false;render()}
        const s=await requestBot(op||'start',{mode,id:storedID,ticket:current?.ticket,confirm:true});
        el('robotMessage').textContent='';
        show(s);
    }catch(e){el('robotMessage').textContent=e.message}
    finally{if(!stop)busy=false}
}
for(const b of controls){
    b.disabled=!!b.dataset.run;
    b.onclick=()=>control(b.dataset.op,b.dataset.run);
}
window.addEventListener('keydown',e=>{
    if(e.target.matches?.('input') && !current?.active) return;
    if(e.code==='Space'){e.preventDefault();if(!e.repeat)control('stop')}
});
setInterval(async()=>{
    if(document.hidden||polling)return;
    polling=true;
    try{show(await requestBot('beat'))}
    catch(e){el('mode').textContent='Server unavailable · check motor power';for(const b of controls)if(b.dataset.run||b.dataset.op==='resume')b.disabled=true}
    finally{polling=false}
},150);
