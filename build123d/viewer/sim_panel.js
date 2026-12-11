/*
 * Simulation panel shared by the 2D page (index.html) and the 3D page (3d.html): port and coil
 * controls, scenarios, readouts, charts and CSV export, running sim/dccd_sim.js.
 * The page supplies the markup (#sim, #tabs, #inspect ...) and hooks:
 *   onInit(component)   a model with a simulation was loaded (component, or null)
 *   onPose(angles, out, axial) after each step and on reset (angles: body id -> rad; null on reset;
 *   axial(id): a part's shift along Z (mm); axial.move(id): its move [dx, dy, dz] (mm) or null; axial.turn(id): its
 *   turns [{c, axis, a}] (m, rad) or null, applied after the move;
 *                       axial: part id -> axial shift in mm along the case axis, or null)
 *   note                text appended to the panel's note
 */
(function(){
"use strict";
window.SimPanel={create:function(opts){
opts=opts||{};
const $=id=>document.getElementById(id);
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
// ---- Simulation (sim/dccd_sim.js) -------------------------------------------------------
const RPM=Math.PI/30;
const SERIES=[{k:'front',name:'Front (sun)',short:'Front',v:'--s1'},{k:'rear',name:'Rear (carrier)',short:'Rear',v:'--s2'},{k:'input',name:'DCCD case',short:'Case',v:'--s3'}];
const GEARS=['r','n','1','2','3','4','5','6'],gearName=g=>g==='r'?'Reverse':g==='n'?'Neutral':['1st','2nd','3rd','4th','5th','6th'][g-1]+' gear';
const CRANK={title:'Engine',sub:'the crankshaft, on the flywheel: the engine drives here, through the clutch to the main shaft. At 0 the throttle is shut and it idles at 700 rpm; its limiter cuts the fuel at 7,900 rpm; it lifts off while you shift',modes:['torque','speed']};
const PORTS={
  input:{title:'Main shaft',sub:'the gearbox\'s input, from the clutch: the engine drives here',modes:['torque','speed']},
  front:{title:'Front output',sub:'sun gear, through the drive pinion shaft and front differential (3.9:1, APTRAC) to both front wheels; on the dyno each wheel\'s roller resists by its own torque, at the wheel; otherwise set at the sun, shared between the wheels',modes:['dyno','load','speed','torque']},
  rear:{title:'Rear output',sub:'carrier, through the transfer gears (1:1), propeller shaft and rear differential (3.9:1, LSD) to both rear wheels; on the dyno each wheel\'s roller resists by its own torque, at the wheel; otherwise set at the carrier, shared between the wheels',modes:['dyno','load','speed','torque']}};
const MODE={torque:'Torque',speed:'Speed',load:'Road load',dyno:'Dyno'};
const SLIDERS={ // per mode: [key, label, min, max, step, unit]
  torque:{input:[['torque','Engine torque',-100,400,5,'N·m']],out:[['torque','Load torque',0,1500,10,'N·m']]},
  speed:[['speed','Speed',0,3000,10,'rpm']],inspeed:[['speed','Speed',0,7500,25,'rpm']],
  load:[['road','Road speed',0,3000,5,'rpm'],['grip','Grip',0,3000,5,'N·m']],
  dyno:[['left','Left wheel',0,1000,5,'N·m'],['right','Right wheel',0,1000,5,'N·m']]};
const PRESETS=[
  // On a chassis dyno: each wheel on its own roller, resisting by a set torque; the speed builds while the engine out-pulls them.
  {id:'dyno',name:'Dyno: 3rd, 50 N·m at each wheel',ui:{gear:'3',input:{mode:'torque',torque:85},front:{mode:'dyno',left:50,right:50},rear:{mode:'dyno',left:50,right:50},coil:0,dial:0}},
  {id:'cruise',name:'Cruising, open',ui:{gear:'3',input:{mode:'torque',torque:85},front:{mode:'load',road:955,grip:2000},rear:{mode:'load',road:955,grip:2000},coil:0,dial:0}},
  {id:'reverse',name:'Reversing',ui:{gear:'r',input:{mode:'torque',torque:40},front:{mode:'load',road:200,grip:2000},rear:{mode:'load',road:200,grip:2000},coil:0,dial:0}},
  {id:'ice',name:'Front wheels on ice, open',ui:{gear:'3',input:{mode:'speed',speed:1775},front:{mode:'load',road:955,grip:30},rear:{mode:'load',road:955,grip:2000},coil:0,dial:0}},
  {id:'icelock',name:'Front wheels on ice, locking',ui:{gear:'3',input:{mode:'speed',speed:1775},front:{mode:'load',road:955,grip:30},rear:{mode:'load',road:955,grip:2000},coil:53.9,dial:5}},
  {id:'rearice',name:'Rear wheels on ice, open',ui:{gear:'3',input:{mode:'speed',speed:1775},front:{mode:'load',road:955,grip:2000},rear:{mode:'load',road:955,grip:30},coil:0,dial:0}},
  {id:'turn',name:'Tight turn, locked (binding)',ui:{gear:'3',input:{mode:'torque',torque:30},front:{mode:'load',road:1000,grip:2000},rear:{mode:'load',road:955,grip:2000},coil:53.9,dial:5}},
  {id:'bench',name:'Bench: outputs held apart',ui:{gear:'n',input:{mode:'torque',torque:0},front:{mode:'speed',speed:1100},rear:{mode:'speed',speed:900},coil:25}},
  // Carrier held still and the sun driven: the pinions spin in place and turn the case (ring).
  {id:'held',name:'Bench: carrier held, sun driven',ui:{gear:'n',input:{mode:'torque',torque:0},front:{mode:'speed',speed:300},rear:{mode:'speed',speed:0},coil:0,dial:0}}];
// The coil is set by the DCCD control module (sim/dccd_ecu.js: mode, dial, parking brake), or
// directly as a duty for bench work. coil: the direct PWM duty in %.
const UI={gear:'3',pedal:0,coil:0,pwm:{sw:false,f:300},control:'ecu',ecu:{mode:'manual',dial:0,parking_brake:false}};
let ecuDoc=null;                           // the model's controller document, if it has one
// Gear changes move the shift mechanism (shifter.shifts) over UI.shiftTime seconds: the engaged gear is drawn out to
// neutral, the lever crosses to the new gate, and the new gear goes in. The drive is in neutral from the start until the
// new sleeve is home. MECH: each gate item's value (deg, or a move [dx, dy, dz] mm) where the lever is across the gate,
// the gear whose engage items apply and how far in it is (0..1), and the gear the simulation drives in.
const MECH={gate:{},slid:'n',s:0,engaged:'n'};let shiftTween=null,gateItems=null;UI.shiftTime=0.6;
let sim=null,simRunning=false,simOut=null,hist=[],charts=[],lastRO=0,simModel=null;

function freshUI(){for(const k in PORTS)UI[k]={mode:PORTS[k].modes[0],torque:k==='input'?85:0,speed:k==='input'?1775:955,road:955,grip:2000,left:50,right:50};UI.coil=0;UI.pedal=0;UI.ecu={mode:'manual',dial:0,parking_brake:false};}
function ecuOut(){return ecuDoc?DCCDECU.evaluate(ecuDoc,UI.ecu):null;}
function byEcu(){return !!ecuDoc&&UI.control==='ecu';}
function dialText(){const l=ecuDoc.manual.levels[UI.ecu.dial];return l?l.lock_pct+' % lock':'–';}
function ecuText(sup){const o=ecuOut();if(!o)return '';
  if(o.freed_by==='parking_brake')return 'Free: the parking brake frees the differential (documented).';
  if(o.placeholder)return 'AUTO lit. How auto mode sets the lock is not documented, so this model leaves the differential free.';
  return 'Indicator '+o.lock_pct+' % · duty '+fmt(o.duty*100,1)+' % · '+fmt(o.duty*sup,1)+' V';}
function slidersFor(k){const m=UI[k].mode;if(k==='input'&&m==='speed')return SLIDERS.inspeed;return m==='torque'?SLIDERS.torque[k==='input'?'input':'out']:SLIDERS[m];}
function fmt(v,d){return v==null||!isFinite(v)?'–':(+v).toFixed(d);}

function renderPorts(){
  const h=[];
  for(const k in PORTS){const P=k==='input'&&sim&&sim.clutchEl?CRANK:PORTS[k],u=UI[k];
    h.push('<fieldset class="port" data-port="'+k+'"><legend>'+P.title+' <span>'+P.sub+'</span></legend>'+
      (k==='input'&&sim&&sim.clutchEl?'<div class="prow"><span>Clutch pedal</span><input type="range" data-key="pedal" min="0" max="100" step="1" value="'+UI.pedal+'" aria-label="Clutch pedal"><output>'+pedalText()+'</output></div>':'')+
      (k==='input'&&sim&&sim.hasGears?'<div class="prow"><span>Gear</span><div class="seg gears" role="group" aria-label="Gear" style="grid-column:2/-1;justify-self:start">'+GEARS.map(g=>'<button type="button" data-gear="'+g+'" aria-label="'+gearName(g)+'" aria-pressed="'+(UI.gear===g)+'">'+g.toUpperCase()+'</button>').join('')+'</div></div>'+
        (simModel&&simModel.shifts?'<div class="prow"><span>Shift time</span><input type="range" data-key="shift_time" min="0" max="2" step="0.1" value="'+UI.shiftTime+'" aria-label="Shift time: gear to neutral to gear"><output>'+shiftText()+'</output></div>':''):'')+
      '<div class="seg" role="group" aria-label="'+P.title+' drive">'+P.modes.map(m=>'<button type="button" data-mode="'+m+'" aria-pressed="'+(u.mode===m)+'">'+MODE[m]+'</button>').join('')+'</div>'+
      slidersFor(k).map(([key,lab,mn,mx,stp,unit])=>'<div class="prow"><span>'+lab+'</span><input type="range" data-key="'+key+'" min="'+mn+'" max="'+mx+'" step="'+stp+'" value="'+u[key]+'" aria-label="'+P.title+' '+lab+'"><output>'+u[key]+' '+unit+'</output></div>').join('')+
      '</fieldset>');}
  const sup=simModel&&simModel.simDoc?simModel.simDoc.elements.find(e=>e.id==='coil').supply_voltage:13.5;
  const ctl=byEcu(),n=ecuDoc?ecuDoc.manual.levels.length-1:0,auto=UI.ecu.mode==='auto';
  h.push('<fieldset class="port" data-port="coil"><legend>Electromagnet <span>'+(ctl?'set by the DCCD control module: dial → lock ratio (documented) → PWM duty (2008MY table, an estimate) of a '+sup+' V supply':'PWM duty from the DCCD ECU, of a '+sup+' V supply (53.9 % = full lock in the 2008 ECU)')+'</span></legend>'+
    (ecuDoc?'<div class="seg" role="group" aria-label="Coil control"><button type="button" data-control="ecu" aria-pressed="'+ctl+'">DCCD controller</button><button type="button" data-control="direct" aria-pressed="'+!ctl+'">Direct duty</button></div>':'')+
    (ctl?'<div class="prow"><span>Mode</span><div class="seg" role="group" aria-label="Controller mode" style="grid-column:2/-1;justify-self:start"><button type="button" data-ecu-mode="manual" aria-pressed="'+!auto+'">Manual</button><button type="button" data-ecu-mode="auto" aria-pressed="'+auto+'">Auto</button></div></div>'+
      '<div class="prow"><span>Dial</span><input type="range" data-key="dial" min="0" max="'+n+'" step="1" value="'+UI.ecu.dial+'" aria-label="Centre differential control dial"'+(auto?' disabled':'')+'><output>'+dialText()+'</output></div>'+
      '<div class="prow"><label class="ctl" style="grid-column:1/-1"><input type="checkbox" data-key="parking_brake"'+(UI.ecu.parking_brake?' checked':'')+'> Parking brake applied</label></div>'+
      '<p class="note" id="ecuOut" style="margin:2px 0 6px">'+esc(ecuText(sup))+'</p>'
    :'<div class="prow"><span>Duty</span><input type="range" data-key="coil" min="0" max="100" step="0.5" value="'+UI.coil+'" aria-label="Coil PWM duty"><output>'+dutyText(UI.coil,sup)+'</output></div>')+
    '<div class="prow"><label class="ctl" style="grid-column:1/3"><input type="checkbox" data-key="pwm_sw"'+(UI.pwm.sw?' checked':'')+'> Pulse the PWM (on/off switching)</label>'+
    '<select data-key="pwm_f" aria-label="PWM frequency">'+[300,1000,2000].map(f=>'<option value="'+f+'"'+(f==UI.pwm.f?' selected':'')+'>'+f+' Hz</option>').join('')+'</select></div></fieldset>');
  $('simPorts').innerHTML=h.join('');
}
function pedalText(){return UI.pedal?UI.pedal+' % down':'up (engaged)';}
function shiftText(){return UI.shiftTime>0?UI.shiftTime.toFixed(1)+' s':'instant';}
function shiftsOf(){return simModel&&simModel.shifts;}
function items(){                          // every gate item (by id) any gear has: where it turns or which way it moves
  if(gateItems||!shiftsOf())return gateItems||{};
  gateItems={};for(const g in shiftsOf())for(const it of shiftsOf()[g].gate)if(!gateItems[it.id])gateItems[it.id]=it;return gateItems;}
const zero=it=>it.kind==='turn'?0:[0,0,0];
function gateOf(g){const sh=shiftsOf()&&shiftsOf()[g.toUpperCase()],o={};for(const id in items())o[id]=zero(items()[id]);
  if(sh)for(const it of sh.gate)o[it.id]=it.kind==='turn'?it.deg:it.d.slice();return o;}
const same=(a,b)=>Object.keys(a).every(k=>Array.isArray(a[k])?a[k].every((v,i)=>Math.abs(v-b[k][i])<1e-6):Math.abs(a[k]-b[k])<1e-6);
function setMech(g){Object.assign(MECH,{gate:gateOf(g),slid:g,s:g==='n'?0:1,engaged:g});shiftTween=null;if(sim)sim.lift=false;}
// The legs of a shift from where the mechanism is now: out (if a gear is in), across (if the gate changes), in (unless
// to neutral); the shift time is shared out by how far each goes (a whole slide or a crossing counts 1).
function startShift(to){
  if(!(UI.shiftTime>0)||!shiftsOf()){setMech(to);return;}
  const b=gateOf(to),legs=[];
  if(MECH.s>0&&MECH.slid!==to)legs.push({k:'out',w:MECH.s});
  if(!same(MECH.gate,b))legs.push({k:'turn',w:1});
  if(to!=='n')legs.push({k:'in',w:MECH.slid===to?1-MECH.s:1});
  const W=legs.reduce((a,l)=>a+l.w,0);
  if(!(W>0)){setMech(to);return;}
  for(const l of legs){l.d=UI.shiftTime*l.w/W;l.t=0;l.start=null;}
  shiftTween={to,b,legs,i:0};MECH.engaged='n';if(sim)sim.lift=true;   // the driver lifts off the throttle while shifting
}
function advanceShift(dt){
  const T=shiftTween;if(!T)return;
  while(T&&dt>0&&T.i<T.legs.length){
    const l=T.legs[T.i];if(!l.start)l.start={s:MECH.s,gate:JSON.parse(JSON.stringify(MECH.gate))};
    const step=Math.min(dt,l.d-l.t);l.t+=step;dt-=step;
    const u=l.d>0?Math.min(1,l.t/l.d):1,e=u*u*(3-2*u);          // eased
    if(l.k==='out'){MECH.s=l.start.s*(1-e);if(u>=1)MECH.slid='n';}
    else if(l.k==='turn'){for(const id in T.b){const a=l.start.gate[id],b=T.b[id];
      MECH.gate[id]=Array.isArray(b)?b.map((v,i)=>a[i]+(v-a[i])*e):a+(b-a)*e;}}
    else{MECH.slid=T.to;MECH.s=l.start.s+(1-l.start.s)*e;}
    if(u>=1)T.i++;}
  if(T.i>=T.legs.length){setMech(T.to);pushPorts();if(!simRunning&&sim){simOut=sim.outputs();drawSim(true);}}
}
function dutyText(d,sup){return fmt(d,1)+' % · '+fmt(d/100*sup,1)+' V';}
function pushPorts(){
  if(!sim)return;
  if(sim.hasGears)sim.gear=MECH.engaged;
  sim.pedal=UI.pedal/100;
  for(const k in PORTS){const u=UI[k],p=sim.ports[k],d=k==='input'?1:roll();
    p.mode=u.mode;p.left=u.left;p.right=u.right;p.torque=k==='input'?u.torque:-d*u.torque;p.speed=d*u.speed*RPM;p.roadSpeed=d*u.road*RPM;p.grip=u.grip;p.stiffness=400;p.follow=0.05;}
  sim.coil.duty=byEcu()?ecuOut().duty:UI.coil/100;sim.coil.switched=UI.pwm.sw;sim.coil.frequency=+UI.pwm.f;
}
// Which way the car rolls in the selected gear: the outputs' sliders are speeds in that direction.
function roll(){return sim&&sim.hasGears&&UI.gear==='r'?-1:1;}
function startSpeed(){const f=UI.front,i=UI.input;return (f.mode==='speed'?roll()*f.speed:f.mode==='load'?roll()*f.road:i.mode==='speed'&&sim.ratio()?i.speed/sim.ratio():0)*RPM;}
function resetSim(){
  if(!sim)return;sim.reset();gateItems=null;setMech(UI.gear);pushPorts();sim.setSpeed(startSpeed());
  hist=[];simOut=sim.outputs();lastAngles=null;if(opts.onPose)opts.onPose(null,simOut,sim.hasGears?axialOf(simOut):null);if(flow){flow.spin(null);flow.update(simOut);}drawSim(true);
}
function applyPreset(id){const p=PRESETS.find(x=>x.id===id);if(!p)return;freshUI();UI.gear=p.ui.gear;
  for(const k in PORTS)Object.assign(UI[k],p.ui[k]);
  // A driver's setting goes through the module; a bench duty (or a model without the module) is set directly.
  if(ecuDoc&&p.ui.dial!=null){UI.control='ecu';UI.ecu.dial=p.ui.dial;}else{UI.control='direct';UI.coil=p.ui.coil;}
  renderPorts();resetSim();}

function showTab(t){
  if(t==='simulate'&&!simModel)t='inspect';
  const sim_=t==='simulate';$('inspect').hidden=sim_;$('inspect').style.display=sim_?'none':'flex';$('sim').hidden=!sim_;
  document.querySelector('main').classList.toggle('simming',sim_);
  $('tabs').querySelectorAll('button').forEach(b=>{const on=b.dataset.tab===t;b.setAttribute('aria-selected',on);b.setAttribute('aria-pressed',on);});
  if(sim_)drawSim(true);
}
$('tabs').onclick=e=>{const b=e.target.closest('button');if(b)showTab(b.dataset.tab);};
// Axial motion the ball cam causes (SPEC.md 3.6): the balls climb their ramps by `lift`, pushing the
// carrier (with its pinions) forward into the LSD pack, whose plates close up towards the front washer;
// the balls sit halfway. The armature's travel is drawn from its pull (display only: the air gap is not
// in the physics). True size by default (tenths of a millimetre); optionally magnified.
const MAGNIFY=10,ARMATURE_GAP_MM=0.5;
const AX_CARRIER=['carrier_front','carrier_rear','pinion_pin','carrier_screw','pinion_inner_','pinion_outer_'];
function axialOf(o){
  if(!o||!o.cam)return null;
  const m=$('simAx')&&$('simAx').checked?MAGNIFY:1,L=o.cam.lift*1000*m,F=o.coil.magnetForce||0,A=ARMATURE_GAP_MM*m*F/(F+500);
  // the selected gear (shifter.shifts): what slides (the sleeve that locks it, its fork, rod and shifter arm, the striking
  // rod and the shifter arm shaft with their arms), and what turns into its gate (about the two shafts' axes)
  // the shift mechanism, as MECH has it: each part's move (mm) and turns (about an axis through a point, m and rad)
  const mv={},tr={},add=(it,v)=>{for(const p of it.parts){
    if(it.kind==='turn'){if(v)(tr[p]=tr[p]||[]).push({c:it.at.map(x=>x/1000),axis:it.axis,a:v*Math.PI/180});}
    else{const m=mv[p]=mv[p]||[0,0,0];for(let i=0;i<3;i++)m[i]+=v[i];}}};
  for(const id in items())add(items()[id],MECH.gate[id]);
  const eng=shiftsOf()&&MECH.slid!=='n'&&shiftsOf()[MECH.slid.toUpperCase()];
  if(eng&&MECH.s>0)for(const it of eng.engage)add(it,it.kind==='turn'?it.deg*MECH.s:it.d.map(v=>v*MECH.s));
  const f=id=>{
    if(mv[id])return mv[id][2];
    if(AX_CARRIER.some(x=>id.startsWith(x)))return -L;
    let k=/^lsd_clutch_(?:inner|outer)_(\d+)$/.exec(id);if(k)return -L*k[1]/12;
    if(id.startsWith('cam_ball'))return -L/2;
    if(id==='armature')return A;
    k=/^pilot_clutch_(?:inner|outer)_(\d+)$/.exec(id);if(k)return A*(8-k[1])/8;
    return 0;};
  f.turn=id=>tr[id]||null;                  // its turns in order: [{c: [x, y, z] (m), axis, a (rad)}], or null
  f.move=id=>mv[id]||null;                  // its move [dx, dy, dz] (mm), or null
  return f;
}
function pose(){if(opts.onPose&&simOut)opts.onPose(viewAngles(lastAngles),simOut,axialOf(simOut));}
// Viewing frame: "Watch from the carrier" subtracts the carrier's angle from every body, so the
// carrier stands still and the gears are seen rolling against each other (the housing then turns
// backwards). The simulation itself is unchanged.
function viewAngles(a){
  if(!a||!$('simRel')||!$('simRel').checked)return a;
  const c=a.carrier||0,o={};for(const k in a)o[k]=a[k]-c;if(simModel&&simModel.simDoc)for(const b of simModel.simDoc.bodies)if(b.fixed)o[b.id]=-c;return o;}
let flow=null,lastAngles=null;
function ensureExtras(){
  if($('flowCard'))return;
  const head=document.querySelector('#sim .simhead');
  const rel=document.createElement('label');rel.className='ctl';
  rel.innerHTML='<input type="checkbox" id="simRel"> Watch from the carrier';
  head.appendChild(rel);
  const ax=document.createElement('label');ax.className='ctl';
  ax.innerHTML='<input type="checkbox" id="simAx"> Magnify axial motion ×'+MAGNIFY;
  ax.title='The ball cam moves the carrier and the clutch plates by tenths of a millimetre; this draws those moves '+MAGNIFY+' times larger (parts may then overlap). Angles stay true.';
  head.appendChild(ax);
  $('simRel').onchange=()=>{if(lastAngles)pose();if(flow)flow.spin(viewAngles(lastAngles));};
  $('simAx').onchange=()=>{if(lastAngles)pose();};
  if(opts.onFlow&&window.DrivetrainFlow){
    const fl=document.createElement('label');fl.className='ctl';
    fl.innerHTML='<input type="checkbox" id="simFlow"> Show power flow';
    fl.title='Colours each part by the power going through it, as a share of the engine\'s; bands move the way it flows. Hover a part for its numbers.';
    head.appendChild(fl);
    $('simFlow').onchange=e=>opts.onFlow(e.target.checked);
  }
  const card=document.createElement('div');card.className='card';card.id='flowCard';
  card.innerHTML='<h2>Power flow</h2><div id="flow"></div><p class="note">Solid links carry torque, thicker for more; dashed links carry force. Markers in the boxes turn with each part (pinions: their spin on their pins). Mesh torques are shown without the parts\' inertia.</p>';
  head.insertAdjacentElement('afterend',card);
}
// A model may carry a drivetrain system (the DCCD as its root plus the stages built around it, the
// rest stubs): merge it into one component, as every engine does (SPEC.md section 9).
function simDoc(m){
  if(!m||!m.sim)return null;
  if(m.sim.format!=='drivetrain-system/1')return m.sim;
  if(!m._merged)m._merged=DrivetrainSim.mergeSystem(m.sim,m.sim_components);
  return m._merged;
}
function initSim(m){
  simModel=m&&m.sim?m:null;$('tabSim').hidden=!simModel;if(!simModel)showTab('inspect');
  const doc=simModel&&window.DrivetrainSim?simDoc(simModel):null;
  if(simModel)simModel.simDoc=doc;
  if(opts.onInit)opts.onInit(doc);
  if(!simModel||!window.DCCDSim){sim=null;return;}
  sim=new DCCDSim.DCCD(doc);
  ecuDoc=window.DCCDECU&&m.sim_controllers&&m.sim_controllers.dccd_ecu||null;
  ensureExtras();
  flow=window.FlowChart?FlowChart.create($('flow'),doc,m.sim_components&&m.sim_components.dccd):null;
  $('simPreset').innerHTML=PRESETS.map(p=>'<option value="'+p.id+'">'+esc(p.name)+'</option>').join('');
  buildCharts();
  applyPreset(PRESETS[0].id);
  const lsd=doc.elements.find(e=>e.id==='lsd'),cam=doc.elements.find(e=>e.id==='cam'),rd=doc.elements.find(e=>e.id==='rear_diff.lsd_left');
  const stubs=(m.sim.components||[]).filter(c=>c.status==='stub').length;
  $('simNote').textContent='Gear teeth, clutch radii, plate counts, ball cam geometry ('+cam.balls+' balls on '+(cam.ramp_angle*180/Math.PI).toFixed(0)+'° ramps at r '+(cam.radius*1000).toFixed(1)+' mm) and inertias come from the CAD model. The pilot hub is free to wind against the carrier: its lag lifts the balls, which push the carrier into the LSD pack (estimated play '+(cam.clearance*1000).toFixed(1)+' mm, stiffness '+(cam.stiffness/1e6).toFixed(0)+' kN/mm); the clamping force is that compression, so it builds and releases with a lag. The armature\'s travel is drawn, not simulated.'+(m.sim.format==='drivetrain-system/1'?(sim.clutchEl?' The engine drives the flywheel; the clutch (a dry plate, its clamp the diaphragm\'s set load less what the pedal takes off) drives the main shaft, and the selected gear is locked to its shaft by a synchroniser that does not slip: press the pedal to shift smoothly.':' The engine drives the main shaft; the selected gear is locked to its shaft by a synchroniser that does not slip (the clutch is not modelled, so a shift is sudden).')+' The rear path runs through the transfer gears (1:1, helical; they reverse its direction), the propeller shaft'+(rd?' and the rear differential (hypoid 3.9:1; its mechanical LSD clamps a pack on each side with a cam the case torque winds, plus a spring preload: estimated cam angle and friction)':'')+(stubs?'; the '+stubs+' stages beyond, out to the tyres, are stubs until built, so the outputs end in road loads':'; the drive shafts, hubs, wheels and tyres beyond, the tyres on road loads')+(rd?', one per wheel':'')+'.':'')+' The resistance of the coil rises with its temperature (copper); with the PWM pulsed, the current ripples between the on and off edges, and the magnet pull follows the mean current of each step. Estimates: friction ('+lsd.mu+'), the magnet pull curve, coil inductance, supply voltage and heat transfer, so absolute torques are not calibrated. Road load: torque = grip × tanh(400 N·m per rad/s × slip / grip). Dyno: each wheel on its own roller, which resists by its set torque whatever the speed (smoothed through standstill, so a wheel the drive cannot turn stays still); the speed is free, so it builds while the engine out-pulls the rollers, up to the rev limiter.'+(opts.note||'');
}

function sample(o){return {t:o.t,gear:o.gear==='r'?-1:+o.gear||0,rpm_main:o.rpm.input,torque_main:o.torque.input,rpm_input:o.case.speed/RPM,rpm_front:o.rpm.front,rpm_rear:o.rpm.rear,
  torque_input:o.case.torque,torque_front:o.torque.front,torque_rear:o.torque.rear,
  lsd_torque:o.lsd.torque,lsd_capacity:o.lsd.capacity,lsd_slip_rpm:o.lsd.slipRpm,lsd_temp_c:o.lsd.temp,
  pilot_torque:o.pilot.torque,cam_angle_deg:o.cam.angle*180/Math.PI,cam_lift_mm:o.cam.lift*1000,pack_compression_mm:o.cam.compression*1000,cam_force_n:o.camForce,ecu_lock_pct:byEcu()?ecuOut().lock_pct:NaN,coil_duty:o.coil.duty,coil_voltage:o.coil.voltage,coil_current:o.coil.current,coil_resistance:o.coil.resistance,coil_temp_c:o.coil.temp,magnet_force_n:o.coil.magnetForce};}

function simStep(dt){
  if(!sim||!simRunning)return;
  try{simOut=sim.step(dt*(+$('simRate').value));}catch(e){simRunning=false;$('simRun').textContent='Run';$('simState').textContent='Simulation stopped: '+e.message;return;}
  hist.push(sample(simOut));if(hist.length>60000)hist.splice(0,10000);
  lastAngles=simOut.angles;
  pose();
  if(flow)flow.spin(viewAngles(lastAngles));
}

// Charts: one measure per chart, the same colour for a shaft in every chart.
// Canvas needs resolved colours: custom properties may hold light-dark(), so let CSS compute them.
const probe=document.createElement('span');probe.style.display='none';
function css(v){if(!probe.parentNode)$('sim').appendChild(probe);probe.style.color='var('+v+')';return getComputedStyle(probe).color;}
function buildCharts(){
  // Torque and current include zero; speed zooms to the data (a few rpm apart is the story there).
  const defs=[{id:'torque',title:'Torque',unit:'N·m',keys:['torque_front','torque_rear','torque_input'],series:SERIES,zero:true},
              {id:'speed',title:'Speed',unit:'rpm',keys:['rpm_front','rpm_rear','rpm_input'],series:SERIES,zero:false,minSpan:20},
              {id:'coil',title:'Coil current',unit:'A',keys:['coil_current'],series:[{k:'coil',name:'Coil current',short:'',v:'--ink'}],zero:true}];
  $('simCharts').innerHTML='<div class="legendrow" style="grid-column:1/-1">'+SERIES.map(s=>'<span class="chip"><i style="background:var('+s.v+')"></i>'+s.name+'</span>').join('')+'<span style="color:var(--mute)">Speeds are positive rolling forward. Torque: at the case, the engine\'s through the gear; at the outputs, what they deliver</span></div>'+
    defs.map(d=>'<div class="chart"><h3>'+d.title+' <span>'+d.unit+'</span></h3><div class="plot"><canvas data-c="'+d.id+'" role="img" aria-label="'+d.title+' over time"></canvas><div class="tip"></div></div></div>').join('');
  charts=defs.map(d=>{const cv=$('simCharts').querySelector('canvas[data-c="'+d.id+'"]');const ch={...d,cv,tip:cv.nextElementSibling,hover:null};
    cv.addEventListener('pointermove',e=>{const r=cv.getBoundingClientRect();ch.hover=e.clientX-r.left;try{drawChart(ch);}catch(err){console.error(err);}});
    cv.addEventListener('pointerleave',()=>{ch.hover=null;ch.tip.style.display='none';drawChart(ch);});
    return ch;});
}
function windowed(){
  if(!hist.length)return [];
  const span=Math.max(6*(+$('simRate').value),0.02),t1=hist[hist.length-1].t,t0=t1-span;
  let lo=0,hi=hist.length-1;while(lo<hi){const mid=(lo+hi)>>1;if(hist[mid].t<t0)lo=mid+1;else hi=mid;}
  const out=hist.slice(lo),step=Math.max(1,Math.floor(out.length/600));
  return step>1?out.filter((_,i)=>i%step===0||i===out.length-1):out;
}
function niceStep(range){const r=range/3,p=Math.pow(10,Math.floor(Math.log10(r))),f=r/p;return (f<1.5?1:f<3.5?2:f<7.5?5:10)*p;}
function drawChart(ch,pts){
  pts=pts||windowed();const cv=ch.cv,dpr=Math.min(devicePixelRatio||1,2),W=cv.clientWidth,H=cv.clientHeight;if(!W||!H)return;
  if(cv.width!==Math.round(W*dpr)){cv.width=Math.round(W*dpr);cv.height=Math.round(H*dpr);}
  const g=cv.getContext('2d');g.setTransform(dpr,0,0,dpr,0,0);g.clearRect(0,0,W,H);
  const ink=css('--ink'),mute=css('--mute'),grid=css('--grid');
  const L=44,R=ch.keys.length>1?52:10,T=8,B=20,pw=W-L-R,ph=H-T-B;
  g.font='11px Geist,system-ui,sans-serif';
  if(pts.length<2){g.fillStyle=mute;g.fillText('Press Run to start',L,T+ph/2);return;}
  let mn=ch.zero?0:Infinity,mx=ch.zero?0:-Infinity;for(const p of pts)for(const k of ch.keys){const v=p[k];if(v<mn)mn=v;if(v>mx)mx=v;}
  const span=Math.max(mx-mn,ch.minSpan||1e-9);if(mx-mn<span){const c=(mx+mn)/2;mn=c-span/2;mx=c+span/2;}
  if(mx-mn<1e-9)mx+=1;const pad=(mx-mn)*0.08;mx+=pad;if(mn<0||!ch.zero)mn-=pad;
  const t0=pts[0].t,t1=pts[pts.length-1].t,X=t=>L+(t-t0)/Math.max(t1-t0,1e-9)*pw,Y=v=>T+(mx-v)/(mx-mn)*ph;
  const stp=niceStep(mx-mn);g.lineWidth=1;g.textAlign='right';g.textBaseline='middle';
  for(let v=Math.ceil(mn/stp)*stp;v<=mx;v+=stp){const y=Math.round(Y(v))+0.5;g.strokeStyle=Math.abs(v)<stp/1e3?mute:grid;g.beginPath();g.moveTo(L,y);g.lineTo(L+pw,y);g.stroke();g.fillStyle=mute;g.fillText(Math.abs(v)<stp/1e3?'0':(+v.toPrecision(4)).toString(),L-6,y);}
  const ms=(t1-t0)<2;g.textAlign='left';g.textBaseline='alphabetic';g.fillStyle=mute;
  g.fillText((ms?(t0*1000).toFixed(0)+' ms':t0.toFixed(1)+' s'),L,H-5);g.textAlign='right';g.fillText((ms?(t1*1000).toFixed(0)+' ms':t1.toFixed(1)+' s')+' sim time',L+pw,H-5);
  const ends=[];
  ch.keys.forEach((k,j)=>{const s=ch.series[j],col=s.v==='--ink'?ink:css(s.v);g.strokeStyle=col;g.lineWidth=2;g.lineJoin='round';g.beginPath();
    pts.forEach((p,i)=>{const x=X(p.t),y=Y(p[k]);i?g.lineTo(x,y):g.moveTo(x,y);});g.stroke();
    ends.push({y:Y(pts[pts.length-1][k]),s,col});});
  if(ch.keys.length>1){ends.sort((a,b)=>a.y-b.y);for(let i=1;i<ends.length;i++)if(ends[i].y-ends[i-1].y<12)ends[i].y=ends[i-1].y+12;
    g.textAlign='left';g.textBaseline='middle';for(const e of ends){g.strokeStyle=e.col;g.lineWidth=2;g.beginPath();g.moveTo(L+pw+4,e.y);g.lineTo(L+pw+10,e.y);g.stroke();g.fillStyle=ink;g.fillText(e.s.short,L+pw+13,e.y);}}
  if(ch.hover!=null&&ch.hover>=L&&ch.hover<=L+pw){
    const t=t0+(ch.hover-L)/pw*(t1-t0);let best=pts[0];for(const p of pts)if(Math.abs(p.t-t)<Math.abs(best.t-t))best=p;
    const x=Math.round(X(best.t))+0.5;g.strokeStyle=mute;g.lineWidth=1;g.beginPath();g.moveTo(x,T);g.lineTo(x,T+ph);g.stroke();
    ch.keys.forEach((k,j)=>{const s=ch.series[j];g.fillStyle=s.v==='--ink'?ink:css(s.v);g.strokeStyle=css('--panel');g.lineWidth=2;g.beginPath();g.arc(X(best.t),Y(best[k]),4,0,7);g.fill();g.stroke();});
    ch.tip.innerHTML='<div>'+(best.t*1000).toFixed(1)+' ms</div>'+ch.keys.map((k,j)=>'<div><span class="chip"><i style="background:var('+ch.series[j].v+')"></i>'+esc(ch.series[j].name)+'</span> <b>'+fmt(best[k],ch.unit==='A'?2:0)+' '+ch.unit+'</b></div>').join('');
    ch.tip.style.display='block';const tw=ch.tip.offsetWidth;ch.tip.style.left=Math.min(Math.max(0,x+10),W-tw)+'px';ch.tip.style.top='4px';
  }
}
function drawSim(force){
  if(!sim||!simOut)return;
  const now=performance.now();
  if(force||now-lastRO>120){lastRO=now;const o=simOut;if(flow)flow.update(o);
    const row=(s,spd,tq,pw)=>'<tr><td><span class="chip"><i style="background:var('+s.v+')"></i>'+s.name+'</span></td><td>'+fmt(spd,0)+'</td><td>'+fmt(tq,0)+'</td><td>'+fmt(pw/1000,1)+'</td></tr>';
    $('simTable').innerHTML='<tr><th>Shaft</th><th>Speed<br>rpm</th><th>Torque<br>N·m</th><th>Power<br>kW</th></tr>'+
      (sim.hasGears?row({v:'--mute',name:sim.clutchEl?'Engine':'Main shaft'},o.rpm.input,o.torque.input,o.power.input):'')+
      row(SERIES[2],o.case.speed/RPM,o.case.torque,o.case.torque*o.case.speed)+row(SERIES[0],o.rpm.front,o.torque.front,o.power.front)+row(SERIES[1],o.rpm.rear,o.torque.rear,o.power.rear);
    const share=o.frontShare;
    // Outside 0-100 % one axle is being dragged by the other (a locked centre diff in a turn binds).
    const split=share==null?'–':share<0?'binding: front dragged':share>1?'binding: rear dragged':fmt(share*100,0)+' : '+fmt(100-share*100,0);
    $('simMore').innerHTML='<dl><dt>Front : rear</dt><dd>'+split+'</dd><dt>LSD torque</dt><dd>'+fmt(Math.abs(o.lsd.torque),0)+' of '+fmt(o.lsd.capacity,0)+' N·m</dd><dt>LSD slip</dt><dd>'+fmt(o.lsd.slipRpm,1)+' rpm</dd><dt>LSD pack</dt><dd>'+fmt(o.lsd.temp,1)+' °C, '+fmt(o.lsd.power/1000,2)+' kW heat</dd></dl>'+
      '<dl>'+(byEcu()?'<dt>DCCD module</dt><dd>'+esc(UI.ecu.mode==='auto'?'auto (placeholder: free)':UI.ecu.parking_brake?'manual, freed by the parking brake':'manual, '+ecuOut().lock_pct+' % lock')+'</dd>':'')+'<dt>Coil</dt><dd>'+fmt(o.coil.duty*100,1)+' % duty'+(o.coil.switched?' pulsed at '+o.coil.frequency+' Hz':', averaged')+'</dd><dt>Coil current</dt><dd>'+fmt(o.coil.currentMean,2)+' A at '+fmt(o.coil.resistance,2)+' Ω, '+fmt(o.coil.temp,1)+' °C</dd><dt>Magnet pull</dt><dd>'+fmt(o.coil.magnetForce,0)+' N</dd><dt>Pilot clutch</dt><dd>'+fmt(Math.abs(o.pilot.torque),1)+' of '+fmt(o.pilot.capacity,1)+' N·m</dd><dt>Pilot hub</dt><dd>wound '+fmt(o.cam.angle*180/Math.PI,1)+'° against the carrier</dd><dt>Ball lift</dt><dd>'+fmt(o.cam.lift*1000,2)+' mm ('+(o.cam.lift<o.cam.clearance?'closing the '+fmt(o.cam.clearance*1000,1)+' mm play':'pack squeezed '+fmt(o.cam.compression*1000,2)+' mm')+(o.cam.depth&&o.cam.lift>o.cam.depth?', balls bottomed out':'')+')</dd><dt>Ball cam force</dt><dd>'+fmt(o.cam.force/1000,2)+' kN</dd></dl>';
    const lock=o.lsd.capacity<1?['','Open: no coil current']:o.lsd.locked?['lock','Locked']:['slip','Slipping'];
    const w=o.warnings.slice();if(o.coil.overCurrent)w.push('Coil current is above the 4 A the ECU allows.');
    const dir=Math.abs(o.rpm.front+o.rpm.rear)<2?'standing':o.rpm.front+o.rpm.rear>0?'rolling forward':'rolling back';
    $('simState').innerHTML=(sim.hasGears?'<span class="badge"><i style="background:var(--mute)"></i>'+gearName(o.gear)+(o.ratio?' '+Math.abs(o.ratio).toFixed(3):'')+', '+dir+'</span>':'')+'<span class="badge '+lock[0]+'"><i></i>LSD '+lock[1]+'</span><span class="badge"><i style="background:var(--s1)"></i>t = '+fmt(o.t,3)+' s</span>'+w.map(x=>'<span class="badge warn"><i></i>'+esc(x)+'</span>').join('');
  }
  const pts=windowed();for(const ch of charts)drawChart(ch,pts);
}
// Inside the Claude artifact viewer, files go through its downloads capability (the viewer
// confirms the save); opened anywhere else, a plain download link works.
let saver=null;
if(window.claude&&typeof window.claude.use==='function')window.claude.use('downloads').then(n=>{saver=n;}).catch(()=>{});
function csvNote(t){const n=$('simCsvNote');n.textContent=t;n.hidden=!t;}
async function downloadCsv(){
  if(!hist.length){csvNote('Run the simulation first: there is nothing recorded yet.');return;}
  const keys=Object.keys(hist[0]);
  const csv=keys.join(',')+'\n'+hist.map(r=>keys.map(k=>+r[k].toPrecision(7)).join(',')).join('\n');
  csvNote('');
  if(saver){
    try{await saver.save({filename:'dccd_sim.csv',data:csv});}
    catch(e){const c=e&&e.code;
      csvNote(c==='declined'?'':c==='rate_limited'?'A save is already waiting for an answer; try again in a moment.':c==='host_unavailable'?'This app cannot save files; open the viewer in a browser to download the CSV.':'Saving is not available here.');}
    return;
  }
  if(window.claude){csvNote('Saving is not available in this view.');return;}
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([csv],{type:'text/csv'}));a.download='dccd_sim.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
}
$('simRun').onclick=()=>{simRunning=!simRunning;$('simRun').textContent=simRunning?'Pause':'Run';};
$('simReset').onclick=()=>resetSim();
$('simPreset').onchange=e=>applyPreset(e.target.value);
$('simCsv').onclick=downloadCsv;
$('simRate').onchange=()=>drawSim(true);
$('simPorts').addEventListener('click',e=>{
  const cb=e.target.closest('button[data-control]');
  if(cb){if(cb.dataset.control==='direct'&&byEcu())UI.coil=Math.round(ecuOut().duty*200)/2;   // carry on from the module's duty
    UI.control=cb.dataset.control;renderPorts();pushPorts();return;}
  const gb=e.target.closest('button[data-gear]');if(gb){UI.gear=gb.dataset.gear;renderPorts();startShift(UI.gear);pushPorts();if(!simRunning&&simOut){simOut=sim.outputs();if(lastAngles)pose();else if(opts.onPose)opts.onPose(null,simOut,axialOf(simOut));drawSim(true);}return;}
  const mb=e.target.closest('button[data-ecu-mode]');if(mb){UI.ecu.mode=mb.dataset.ecuMode;renderPorts();pushPorts();return;}
  const b=e.target.closest('button[data-mode]');if(!b)return;const k=b.closest('fieldset').dataset.port;UI[k].mode=b.dataset.mode;renderPorts();pushPorts();});
$('simPorts').addEventListener('input',e=>{const t=e.target;if(t.type!=='range')return;const k=t.closest('fieldset').dataset.port,key=t.dataset.key,v=+t.value;
  const sup=simModel.simDoc.elements.find(e=>e.id==='coil').supply_voltage;
  if(key==='dial'){UI.ecu.dial=v;t.nextElementSibling.textContent=dialText();$('ecuOut').textContent=ecuText(sup);pushPorts();return;}
  if(key==='pedal'){UI.pedal=v;t.nextElementSibling.textContent=pedalText();pushPorts();return;}
  if(key==='shift_time'){UI.shiftTime=v;t.nextElementSibling.textContent=shiftText();return;}
  if(k==='coil'){UI.coil=v;t.nextElementSibling.textContent=dutyText(v,simModel.simDoc.elements.find(e=>e.id==='coil').supply_voltage);pushPorts();return;}
  UI[k][key]=v;
  const unit=(slidersFor(k).find(x=>x[0]===key)||[])[5]||'';t.nextElementSibling.textContent=v+' '+unit;pushPorts();});
$('simPorts').addEventListener('change',e=>{const t=e.target,key=t.dataset.key;
  if(key==='parking_brake'){UI.ecu.parking_brake=t.checked;$('ecuOut').textContent=ecuText(simModel.simDoc.elements.find(e=>e.id==='coil').supply_voltage);pushPorts();}
  else if(key==='pwm_sw'){UI.pwm.sw=t.checked;pushPorts();}else if(key==='pwm_f'){UI.pwm.f=+t.value;pushPorts();}});


return {
  init:initSim,
  frame(dt){
    if(shiftTween){advanceShift(dt);if(!simRunning&&simOut&&opts.onPose){if(lastAngles)pose();else opts.onPose(null,simOut,axialOf(simOut));}}
    simStep(dt);if(sim&&simRunning)drawSim();},
  redraw(){drawSim(true);},
  showTab,
  get out(){return simOut;},
  flows(){return sim&&window.DrivetrainFlow?DrivetrainFlow.flows(sim.engine):null;},
  get running(){return simRunning;},
  get model(){return simModel;},
};
}};
})();
