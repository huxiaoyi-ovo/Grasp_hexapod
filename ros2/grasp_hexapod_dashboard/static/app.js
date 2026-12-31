"use strict";
const $ = id => document.getElementById(id);
const all = selector => [...document.querySelectorAll(selector)];
const label = (id, value) => $(id).textContent = value || "—";
function make(tag, content, cls) {
  const item = document.createElement(tag);
  if (cls) item.className = cls;
  if (content != null) item.textContent = content;
  return item;
}
const pages = {
  home:["主控台","M3 3h7v7H3z M14 3h7v7h-7z M3 14h7v7H3z M14 14h7v7h-7z"],
  tree:["行为树","M9 2h6v5H9z M3 17h6v5H3z M15 17h6v5h-6z M12 7v5M6 17v-5h12v5"],
  modes:["模式控制","M3 5h10m4 0h4M3 12h4m4 0h10M3 19h10m4 0h4M13 3h4v4h-4zM7 10h4v4H7zM13 17h4v4h-4z"],
  remote:["LoRa 链路","M12 10v11m-4 0h8M8 7a5 5 0 0 0 0 8m8-8a5 5 0 0 1 0 8M5 3a10 10 0 0 0 0 16M19 3a10 10 0 0 1 0 16"],
  joy:["虚拟手柄","M8 6h8q4 0 5 5l1 6q0 4-4 2l-3-3H9l-3 3q-4 2-4-2l1-6q1-5 5-5M6 11h4M8 9v4M15 12h.1M18 10h.1"],
  sim:["仿真注入","M8 3h8m-6 0v7L3 20q0 1 2 1h14q2 0 2-1l-7-10V3M7 15h10"]
};
const tasks = {RECOVER:"回收任务",RELEASE:"释放任务",DEPLOY:"下放开始",HOIST_DONE:"拉升完成",HOME:"恢复初始",PAUSE:"暂停",RESUME:"继续",ABORT:"中止"};
const modes = {home:"回正",release:"释放",walk:"行走",spin_search:"自转搜索",approach:"接近导航",climb:"攀爬",dock:"八环对接"};
const sensors = {imu:"惯性单元",gps:"卫星定位",rtk:"差分定位",servo:"关节反馈",mono:"底置相机",stereo:"双目相机"};
const toggles = {
  landed:["落地状态","landed","确认落地","not_landed","未落地"],
  encoder:["编码器","encoder_on","恢复","encoder_off","断流"],
  rtk_ok:["定位精度","rtk_ok","正常","rtk_bad","超限"],
  front:["前置图像","front_on","恢复","front_off","断流"],
  dock:["底置图像","dock_on","恢复","dock_off","断流"]
};
let page = "", state = {}, noticeTimer, lastCamera = 0, treeKey = "", eventKey = "";
function icon(data) {
  const svg = document.createElementNS("http://www.w3.org/2000/svg","svg");
  svg.setAttribute("viewBox","0 0 24 24");
  svg.setAttribute("aria-hidden","true");
  const path = document.createElementNS(svg.namespaceURI,"path");
  path.setAttribute("d",data);
  svg.append(path);
  return svg;
}
for (const [key, [text, path]] of Object.entries(pages)) {
  const link = make("a");
  link.href = "#" + key;
  link.append(icon(path),text);
  $("nav").append(link);
}
function theme(light) {
  document.documentElement.classList.toggle("light",light);
  $("theme").replaceChildren(icon(light ? "M20 15A9 9 0 0 1 9 3a9 9 0 1 0 11 12" : "M12 2v2m0 16v2M2 12h2m16 0h2M5 5l1.5 1.5m11 11L19 19M5 19l1.5-1.5m11-11L19 5M7 12a5 5 0 1 0 10 0a5 5 0 1 0-10 0"));
  try {localStorage.setItem("theme",light?"light":"dark");} catch {}
}
try {theme(localStorage.getItem("theme")==="light");} catch {theme(false);}
$("theme").onclick=()=>theme(!document.documentElement.classList.contains("light"));
function control(kind,value,text) {
  const button=make("button",text);
  button.disabled=true;
  Object.assign(button.dataset,{kind,value});
  return button;
}
for (const [key,text] of Object.entries(tasks)) {
  $("ops").append(control("lora",key,text+" · "+key));
  if (!["ABORT","RESUME"].includes(key)) $("tasks").append(control("lora",key,text));
}
for (const [key,text] of Object.entries(modes)) $("modeControls").append(control("mode",key,text));
$("gripControls").append(control("grip","open","打开夹爪"),control("grip","clamp","夹紧测试"));
$("shortcuts").append(control("sim","landed","确认落地"),control("sim","lock","确认锁紧"));
$("lock").append(control("sim","lock","对齐后确认锁紧"));
for (const [key,[title,on,yes,off,no]] of Object.entries(toggles)) {
  const row=make("div",null,"row"), summary=make("span",title);
  summary.id="toggle-"+key;
  row.append(summary,control("sim",on,yes),control("sim",off,no));
  $("toggles").append(row);
}
function navigate() {
  if (page==="joy") release();
  page=Object.hasOwn(pages,location.hash.slice(1))?location.hash.slice(1):"home";
  all(".page").forEach(el=>el.hidden=el.id!==page);
  all("nav a").forEach(el=>el.classList.toggle("active",el.hash==="#"+page));
  label("title",pages[page][0]);
  window.scrollTo(0,0);
}
window.addEventListener("hashchange",navigate);
navigate();
function notice(message) {
  clearTimeout(noticeTimer);
  $("note").textContent=message;
  noticeTimer=setTimeout(()=>$("note").textContent="",4000);
}
async function post(kind,value) {
  try {
    const result=await fetch("/api/command",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify({kind,value}),signal:AbortSignal.timeout(1500)});
    const reply=await result.json();
    if(!result.ok) throw new Error(reply.error||"请求失败");
    if(kind!=="joy") notice("已受理 · "+value+"　最终结果请查看状态与事件记录");
    return true;
  } catch(error) {notice(error.message);return false;}
}
document.addEventListener("click",event=>{
  const button=event.target.closest("button[data-kind]");
  if(!button||button.disabled)return;
  const {kind,value}=button.dataset;
  if(value==="lock"&&!confirm("确认本次对接已锁紧？此操作会触发夹爪。"))return;
  if(value==="ABORT")release();
  post(kind,value);
});
const statusText={idle:"待命",running:"执行中",paused:"已暂停",success:"已完成",failed:"失败",preempted:"已中断"};
const detailText={"call home first":"请先回正","dock:aligned":"已对齐，等待确认锁紧","dock:clamp":"夹爪正在夹紧","gripper:open":"正在打开夹爪",reset:"正在回正","cmd_vel lost":"速度指令已断流","bt PAUSE":"任务暂停",ABORT:"已中止"};
function isPaused(s) {
  return s.mode.status==="paused"||s.bt.phase?.startsWith("任务暂停监护");
}
function guidance(s) {
  if(!s.sim.fresh)return "没有新鲜的模拟状态，控制已锁定";
  if(!s.enabled)return "只读监视中，控制入口未启用";
  if(!s.bt.fresh)return "等待行为树快照";
  if(s.channels.lock)return "八环已对齐，请人工确认锁紧";
  if(s.bt.tree==="遥控测试链")return "进入虚拟手柄页，按 LB 回正后操作";
  const steps={WaitDeployment:"下放时发送 DEPLOY",WaitWinchHoisted:"拉升结束后发送 HOIST_DONE",WaitHomeCmd:"发送 HOME 恢复初始姿态",
    IsLandingConfirmed:"请确认模拟机器人已落地",WaitRtkPrecise:"请在仿真注入页恢复定位精度",
    IsSensorDataOk:"请检查传感器和编码器状态",WaitSensorsReady:"等待传感器就绪"};
  if(isPaused(s))return steps[s.bt.phase]||"任务已暂停，确认状态后继续";
  return steps[s.bt.phase]||(s.channels.lora.includes("RECOVER")?"选择回收或释放任务":s.bt.feedback||"等待当前动作结束");
}
function tree(bt) {
  $("nodes").classList.toggle("stale",!bt.fresh);
  label("root",bt.fresh?bt.root:"快照已过期");
  const key=JSON.stringify(bt.nodes||[]);
  if(key===treeKey)return;
  treeKey=key;
  const items=(bt.nodes||[]).map(n=>{
    const row=make("div",null,"branch "+(n.status==="RUNNING"?"active":""));
    row.style.setProperty("--depth",Math.min(n.depth,16));
    row.append(make("span",(n.leaf?"• ":"▾ ")+n.name+"   "+n.status,n.status));
    if(n.feedback)row.append(make("small",n.feedback));
    return row;
  });
  $("nodes").replaceChildren(...(items.length?items:["等待行为树快照"]));
}
function events(items) {
  const filter=$("filter").value;
  const key=filter+JSON.stringify(items);
  if(key===eventKey)return;
  eventKey=key;
  function show(id,rows) {
    $(id).replaceChildren(...(rows.length?rows.map(item=>{
      const row=make("div",null,"entry");
      row.append(make("time",item.time),make("b",item.source),make("span",item.text));
      return row;
    }):[make("p","暂无记录")]));
  }
  show("events",items.filter(e=>!filter||e.source===filter));
  show("wire",items.filter(e=>["RX","TX"].includes(e.source)));
}
$("filter").onchange=()=>events(state.events||[]);
function showRtk({sim,bt,fix}={}) {
  const bad=sim?.fresh===true&&sim.rtk_ok===false;
  const waiting=bt?.fresh===true&&bt.phase==="WaitRtkPrecise";
  const warning=$("rtkWarning");
  const text=bad?"模拟 RTK 精度超限"+(waiting?" · 行为树正在等待定位精度":""):"";
  if(warning.textContent!==text)warning.textContent=text;
  warning.hidden=!bad;
  $("accuracy").classList.toggle("bad",bad);
  label("accuracy",fix?.fresh?"RTK 三轴方差 "+fix.cov.map(v=>v??"—").join(" / ")+" m²":"等待定位");
}
function sensorReason(raw) {
  const stale="时间戳过期或超前";
  const parts=raw.split(/\s*;\s*/);
  if(parts.every(part=>part==="stale or future stamp"||/^\S+ \(stale or future stamp\)$/.test(part)))return stale;
  return raw.replaceAll("stale or future stamp",stale);
}
function clearCamera(img) {
  img.onload=img.onerror=null;
  img.classList.remove("live");
  img.removeAttribute("src");
}
function update(s) {
  state=s;
  const {bt,mode,health,encoder,channels,sim,remote,system}=s;
  const online=bt.fresh&&mode.fresh&&sim.fresh;
  label("connection",online?"已连接":"状态过期");
  $("connection").className="pill "+(online?"ok":"bad");
  label("ns",s.namespace);
  label("access",s.enabled?"模拟控制":"只读");
  label("system","CPU "+(system.cpu??"—")+"%　内存 "+(system.memory??"—")+"%　负载 "+(system.load??"—"));
  label("treeName",bt.tree);
  const phase=bt.phase==="WaitRtkPrecise"?"等待定位精度":bt.phase;
  label("phase",bt.fresh?(phase||"待命"):"等待快照");
  label("feedback",bt.fresh?(bt.feedback||guidance(s)):"行为树未连接");
  label("mode",mode.fresh?(modes[mode.mode]||"空闲"):"未连接");
  $("modeDetail").title=[mode.status,mode.message].filter(Boolean).join(" · ");
  label("modeDetail",[statusText[mode.status]||mode.status,detailText[mode.message]||mode.message].filter(Boolean).join(" · "));
  label("report",bt.mission||"暂无");
  label("angle",encoder.fresh&&encoder.angle!=null?encoder.angle.toFixed(1)+"° · "+(encoder.landed?"已落地":"未落地"):"编码器无数据");
  showRtk(s);
  const items=health.items||[];
  label("score",health.fresh?items.filter(i=>i.ok).length+" / "+items.length:"等待健康报告");
  $("sensors").replaceChildren(...(items.length?items.map(item=>{
    const card=make("div"), ok=health.fresh&&item.ok;
    card.append(make("b",(ok?"● ":"○ ")+(sensors[item.name]||item.name),ok?"ok":"bad"),
      make("small",health.fresh?(item.hz??"—")+" Hz · "+(item.age??"—")+" s":"报告已过期"));
    if(health.fresh&&!item.ok&&item.reason){
      const reason=make("small",sensorReason(item.reason));
      reason.title=item.reason;
      card.append(reason);
    }
    return card;
  }):["等待健康报告"]));
  label("advice",guidance(s));label("hint",guidance(s));
  const pause=$("tasks").querySelector('[data-value="PAUSE"],[data-value="RESUME"]');
  pause.dataset.value=isPaused(s)?"RESUME":"PAUSE";
  pause.textContent=tasks[pause.dataset.value];
  for (const btn of all("[data-kind]")) {
    const {kind,value}=btn.dataset;
    const enabled=kind==="lora"?channels.lora.includes(value):value==="lock"?channels.lock:channels[kind];
    btn.disabled=!enabled;
    btn.classList.toggle("suggest",enabled&&(["DEPLOY","HOIST_DONE","HOME","lock"].includes(value)||
      value==="landed"&&bt.phase==="IsLandingConfirmed"));
  }
  for(const [key,[title,on,yes,off,no]] of Object.entries(toggles)){
    label("toggle-"+key,title+"　"+(sim.fresh?(sim[key]?(key==="landed"?yes:"正常"):no):"未知"));
  }
  for(const key of ["mode","grip","sim"]){
    const result=s.results[key];
    const active=s.pending[key];
    label(key+"Result",active?"已受理，等待终态 · "+active:result?
      [result.value,result.ok?"成功":"失败",result.message].join(" · "):"尚未发起请求");
  }
  label("joyState",channels.joy?"手柄就绪":"等待遥控测试链");
  label("velocity",remote.fresh?[remote.mode,"前进 "+remote.vx+" m/s","横移 "+remote.vy+" m/s","偏航 "+remote.yaw+" rad/s"].join("　"):"等待遥控指令");
  all("[data-key]").forEach(btn=>btn.disabled=!channels.joy);
  if(!channels.joy)release();
  const getFrames=page==="home"&&Date.now()-lastCamera>420;
  if(getFrames)lastCamera=Date.now();
  for(const key of ["front","dock"]){
    const img=$(key);
    if(!s.cameras[key]){
      clearCamera(img);
    }else if(getFrames){
      const url=location.origin+"/camera/"+key+".jpg?t="+lastCamera;
      img.onload=()=>{
        if(state.cameras?.[key]&&img.currentSrc===url)img.classList.add("live");
      };
      img.onerror=()=>img.classList.remove("live");
      img.src=url;
    }
  }
  tree(bt);events(s.events);
}
async function refresh(){
  try{
    const res=await fetch("/api/state",{signal:AbortSignal.timeout(1400)});
    const s=await res.json();
    if(!s.channels)throw new Error();
    update(s);
  }catch{
    label("connection","连接中断");$("connection").className="pill bad";
    showRtk();
    label("score","等待健康报告");
    label("phase","等待快照");
    label("feedback","行为树未连接");
    label("hint","等待连接");label("advice","等待连接");
    all("[data-kind],[data-key]").forEach(b=>b.disabled=true);
    $("nodes").classList.add("stale");
    all("img").forEach(clearCamera);
    release();state={};
  }finally{setTimeout(refresh,300);}
}
let axes=[0,0,0,0], buttons=[0,0,0,0,0], held=null, sending=false;
function joy(){return post("joy",{axes,buttons});}
function release(){
  if(!held)return;
  held=null;axes.fill(0);buttons.fill(0);
  all(".pad i").forEach(el=>el.style.transform="");
  joy();
}
for(const item of all("[data-key],[data-stick]")){
  function move(e){
    if(!item.dataset.stick||held!==item)return;
    const rect=item.getBoundingClientRect();
    let x=(e.clientX-rect.left-rect.width/2)/(rect.width*.34);
    let y=(e.clientY-rect.top-rect.height/2)/(rect.height*.34);
    if(item.dataset.stick==="yaw")y=0;
    const scale=Math.max(1,Math.hypot(x,y));x/=scale;y/=scale;
    if(item.dataset.stick==="xy"){axes[0]=-x*.2;axes[1]=-y*.2;}else axes[3]=-x*.5;
    item.querySelector("i").style.transform="translate("+x*113+"%,"+y*113+"%)";
  }
  item.onpointerdown=e=>{
    if(held||!state.channels?.joy||!e.isPrimary)return;
    e.preventDefault();item.setPointerCapture(e.pointerId);held=item;
    if(item.dataset.key)buttons[Number(item.dataset.key)]=1;
    move(e);joy();
  };
  item.onpointermove=move;
  item.onpointerup=item.onpointercancel=item.onlostpointercapture=()=>{if(item===held)release();};
}
window.addEventListener("blur",release);
document.addEventListener("visibilitychange",()=>{if(document.hidden)release();});
setInterval(async()=>{
  if(held&&!sending){sending=true;if(!await joy())release();sending=false;}
},65);
refresh();
