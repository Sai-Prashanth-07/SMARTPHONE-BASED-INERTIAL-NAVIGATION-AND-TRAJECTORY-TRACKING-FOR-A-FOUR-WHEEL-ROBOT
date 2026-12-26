const el = id => document.getElementById(id);
let storedID = null, revision = 0, preparedTrajectory = null;
function invalidateTrajectoryPlan(){
    revision++;
    storedID = preparedTrajectory = null;
    el('trajectoryPreview').textContent = '';
    el('trajectoryStatus').textContent = 'Send the current path before running';
    actualTrail = [];
    render();
}
function prepareTrajectory(){
    try {
        if(isDrawing || rawPath.length<2) throw Error('Draw a path first');
        processedPath = buildRoute(rawPath,waypointTolerance);
        const points = processedPath.map(({x,y})=>({x:+x.toFixed(4),y:+y.toFixed(4)}));
        preparedTrajectory = {controller:'phone_feedback',coordinate_system:'LOCAL_GRID',
            speed_mps:.30,max_yaw_rate_rad_s:.50,waypoints:points};
        el('trajectoryPreview').textContent = JSON.stringify(preparedTrajectory,null,2);
        el('trajectoryStatus').textContent = 'Prepared · '+calculatePathLength(points).toFixed(2)+' m';
        render();
        return preparedTrajectory;
    } catch(e){el('trajectoryStatus').textContent=e.message}
}
canvas.addEventListener('pointerdown',()=>{if(isDrawing)invalidateTrajectoryPlan()});
for(const id of ['clearPath','processPath']) el(id).addEventListener('click',invalidateTrajectoryPlan);
const PRESET_LENGTH = 1.2;
for(const [id,x] of [['line',0],['rightL',PRESET_LENGTH],['leftL',-PRESET_LENGTH]]) {
    el(id).onclick=()=>{
        el('clearPath').click();
        rawPath=[{x:0,y:0},{x:0,y:PRESET_LENGTH}];
        if(x)rawPath.push({x,y:PRESET_LENGTH});
        el('processPath').click();
    };
}
el('prepareTrajectory').onclick=prepareTrajectory;
el('downloadTrajectory').onclick=()=>{
    if(!prepareTrajectory())return;
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(preparedTrajectory,null,2)],{type:'application/json'}));
    a.download='trajectory.json'; a.click(); setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};
el('sendTrajectory').onclick=async()=>{
    storedID=null;
    const plan=prepareTrajectory(), rev=revision;
    if(!plan)return;
    el('sendTrajectory').disabled=true;
    try{
        const state=await requestBot('plan',plan);
        if(rev!==revision)return;
        storedID=state.plan_id;
        el('trajectoryStatus').textContent='Stored · '+plan.waypoints.length+' points · align along first leg';
    }catch(e){el('trajectoryStatus').textContent=e.message}
    finally{el('sendTrajectory').disabled=false}
};
