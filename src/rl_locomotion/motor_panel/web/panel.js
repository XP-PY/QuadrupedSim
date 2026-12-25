import {createViewer} from './viewer.js'
import {createPolicyCapture,createPreview} from './preview.js'
import {createControl} from './control.js'
import {createDrive,createWheelCheck} from './drive.js'
import {createUdp} from './udp.js'
import {createOfflineHistory} from './capture.js'

const $ = id => document.getElementById(id)
const put = (id, value) => { $(id).textContent = value }
const format = (x,n=4) => Number.isFinite(x) ? x.toFixed(n) : '—'
const yes = (v,t,f) => v===true?t:v===false?f:'未知'
const leg = {fl:'左前', fr:'右前', bl:'左后', br:'右后'}
const kind = ['髋外展','髋俯仰','膝关节','轮毂']
const motion = {1:'急停',2:'急停恢复',3:'锁定',4:'卧倒',5:'匍匐',7:'站立',8:'同膝',13:'运动',14:'原地',15:'导航',16:'登阶',20:'阻尼'}
const fields = [
  ['position','目标角度','rad'],['velocity','目标角速度','rad/s'],
  ['effort','前馈力矩','N·m'],['kp','位置增益','N·m/rad'],['kd','速度增益','N·m·s/rad'],
  ['duration','持续时间','s']
]
let config, viewer, control, drive, wheelCheck, udp, source, state, selected, degrees=false, channel='q', pending=false
let samples=[], lastUpdate=0, lastLive, lastActive, lastView, pollId=0, lastStop=false
const simulated = ()=>source==='sim'
const previewing = ()=>source==='preview'
let renderPreview,policyCapture
const items = [], drafts = new Map()
const title = i=>leg[config.axes[i].name.slice(0,2)]+' · '+kind[i%4]
const event = text=>{
  const row = document.createElement('div'), time = document.createElement('time')
  row.className='entry'
  time.textContent=new Date().toLocaleTimeString('zh-CN',{hour12:false})
  row.append(time, text)
  $('events').prepend(row)
  if ($('events').childElementCount>30) $('events').lastChild.remove()
}
function metric(id,label,value) {
  const row=document.createElement('div'), b=document.createElement('b')
  row.className='metric'
  b.textContent=value
  row.append(label,b)
  $(id).append(row)
}
function axes(){
  for(const prefix of Object.keys(leg)){
    const group=document.createElement('div')
    group.className='group'
    const top=document.createElement('b')
    top.textContent=leg[prefix]+'  /  '+prefix.toUpperCase()
    group.append(top)
    config.axes.forEach(({name},i)=>{
      if (!name.startsWith(prefix)) return
      const button=document.createElement('button'), value=document.createElement('span')
      button.className='axis'
      button.title=name
      button.dataset.name=name
      const text=document.createElement('span')
      text.textContent=kind[i%4]
      button.append(text,value)
      button.onclick=()=>select(i)
      items[i]={button,value}
      group.append(button)
    })
    $('joints').append(group)
  }
  for (const [key,label,unit] of fields) {
    const row=document.createElement('label')
    row.innerHTML='<span>'+label+' · '+(key==='duration'?'t':key)+'<small>'+unit+'</small></span>'
    const input=document.createElement('input')
    Object.assign(input,{id:key,type:'number',required:true,step:'any'})
    input.oninput=()=>drafts.set(selected,fields.map(([k])=>$(k).value))
    row.append(input)
    $('fields').append(row)
  }
}
function defaults(){
  const axis=config.axes[selected], max=axis.limit
  const bounds=[axis.limits||[-100000,100000],[-50,50],[-max,max],[0,500],[0,10],[0.1,3]]
  const values=drafts.get(selected) || [format(state?.q?.[selected],5),0,0,axis.kp,axis.kd,1]
  fields.forEach(([key],i)=>{
    const input=$(key)
    input.min=bounds[i][0]
    input.max=bounds[i][1]
    input.value=values[i]==='—'?'':values[i]
    input.title=input.min+' ~ '+input.max
  })
}
function select(i){
  selected=i
  samples=[]
  put('jointTitle',title(i))
  put('name',config.axes[i].name)
  items.forEach(({button},j)=>button.classList.toggle('selected',i===j))
  if (simulated()) defaults()
  drive.select(config.axes[i])
  renderData()
  controls()
}
function trace(){
  const canvas=$('chart'), ctx=canvas.getContext('2d')
  const w=canvas.clientWidth,h=canvas.clientHeight,dpr=window.devicePixelRatio
  canvas.width=w*dpr
  canvas.height=h*dpr
  ctx.scale(dpr,dpr)
  if (!samples.length) return
  const lines=previewing()?['measured','target']:[channel]
  const range=samples.flatMap(s=>lines.map(key=>s[key]))
  let min=Math.min(...range), max=Math.max(...range)
  const pad=Math.max((max-min)*0.1,0.005)
  min-=pad;max+=pad
  ctx.font='11px monospace'
  ctx.textBaseline='middle'
  for (let i=0;i<3;i++){
    const y=8+i*(h-16)/2
    ctx.fillStyle='#62748e'
    ctx.fillText(format(max-i*(max-min)/2,3),0,y)
    ctx.fillStyle='#e5ebf4'
    ctx.fillRect(51,y,w-51,1)
  }
  lines.forEach((key,index)=>{
    ctx.beginPath()
    samples.forEach((s,i)=>{
      const x=w-(samples.at(-1).t-s.t)*(w-52)/6000,y=8+(h-16)*(max-s[key])/(max-min)
      if (!i||s.t-samples[i-1].t>550) ctx.moveTo(x,y)
      else ctx.lineTo(x,y)
    })
    ctx.strokeStyle=index?'#00815e':'#2063eb'
    ctx.lineWidth=1.8
    ctx.stroke()
  })
}
function renderData(){
  if (previewing()) renderPreview(state,selected)
  else renderAxis()
  // Software WebGL can starve pointer events and hold renewals during a trial.
  if (state?.pose && viewer && !$('viewport').classList.contains('paused')) {
    const ghost=previewing()&&$('overlay').checked?state.targetPose:null
    const key=source+':'+selected+':'+state.pose.angles.join(',')+':'+(ghost?.angles.join(',')||'')
    if (lastView!==key) viewer.update(state.pose,selected,title(selected),ghost)
    lastView=key
  }
  trace()
}
function renderAxis(){
  const q=state?.q
  const unit=degrees?'°':' rad'
  const a=x=>Number.isFinite(x)?format(degrees?x*180/Math.PI:x,degrees?2:4)+unit:'—'
  items.forEach(({value},i)=>{
    value.textContent=q?format(degrees?q[i]*180/Math.PI:q[i],degrees?2:4):'—'
  })
  const i=selected
  put('angle',format(q?.[i]))
  put('speed',format(state?.v?.[i]))
  put('torque',format(state?.effort?.[i]))
  $('detail').replaceChildren()
  if (simulated()){
    const limits=config.axes[i].limits
    metric('detail','仿真角度',a(q?.[i]))
    metric('detail','模型范围',limits?limits.join(' ~ ')+' rad':'连续旋转')
    metric('detail','执行轴',state?.active!=null?title(state.active):'无')
  } else {
    const sensor=state?.sensor?.[i], echo=state?.echo?.[i]
    metric('detail','编码器',a(q?.[i]))
    metric('detail','同帧指令回显',a(echo))
    if (config.axes[i].name.endsWith('4_foot')){
      const speed=state?.echoVelocity?.[i]
      metric('detail','轮速指令回显',Number.isFinite(speed)?format(speed)+' rad/s':'—')
    }
    metric('detail','模型角度',a(state?.pose?.angles[i]))
    metric('detail','温度 / 电压 / 状态码',sensor?sensor.join(' / '):'—')
    const code=sensor?.[2], message=state?.sensorMessages?.[i]
    if (Number.isInteger(code) && code>=0 && code<=255) {
      const enabled=(code&1)?'已使能':'未使能'
      metric('detail','电机状态',enabled+' · '+(code>>1?'故障码 '+(code>>1):'无故障码'))
    }
    if (message) metric('detail','诊断信息',message)
    $('delta').replaceChildren()
    metric('delta','回显 − 编码器',Number.isFinite(echo)?a(echo-q[i]):'—')
    metric('delta','模型 − 编码器',q?a(state.pose.angles[i]-q[i]):'—')
    const limits=config.axes[i].limits, angle=state?.pose?.angles[i]
    metric('delta','模型范围',limits?limits.join(' ~ ')+' rad':'连续旋转')
    if (limits && (angle<limits[0]||angle>limits[1])) {
      metric('delta','当前显示','超出模型范围')
      $('delta').lastChild.lastChild.className='caution'
    }
  }
}
function loopbackStatus(link){
  $('loopbackStats').hidden=!link
  if(!link) return
  const phases={ready:'握手成功',running:'正在发送',finished:'已完成',stopped:'已停止点动'}
  const wheel=link.name?.endsWith('4_foot')
  put('loopbackPhase',phases[link.phase])
  put('loopbackName',link.name||'等待指令')
  put('loopbackCmd',link.frames)
  put('loopbackRx',link.states)
  put('loopbackTarget',!link.name?'—':wheel?format(link.peakVelocity)+' rad/s':format(link.peakPosition)+' rad · 位置增量')
  put('loopbackSpeed',link.name?format(link.peakSpeed)+' rad/s':'—')
  put('loopbackResult',!link.name?'选择一个关节，可点动或发送五参数目标。所有报文仅在本机回环传输。':
    '逐帧校验通过，其他 15 轴指令未改变。'+(link.restored?'已收到完整参考帧，仿真轴冻结。':''))
}
function controls(){
  const sim=simulated(), s=state||{}, offline=!lastUpdate||performance.now()-lastUpdate>1100
  policyCapture?.(s,previewing(),offline)
  if (previewing() && offline && s.measured){
    delete s.measured
    delete s.prediction
    delete s.targetPose
    samples=[]
    renderData()
  }
  const stale=offline||s.stale||!s.q
  const canStop=sim || config.stop
  $('stop').disabled=!canStop || (!sim && lastStop)
  put('stopText',sim?'仿真急停':config.stop?'请求实机软急停':'实机急停未接入')
  $('connection').className='dot '+(stale?'bad':'ok')
  put('connection',offline?'等待服务':sim?'仿真在线':s.disconnected?'SSH 已断开':stale?'等待实机反馈':'实机在线')
  put('mode',stale?'状态未知':sim?s.stopped?'仿真急停':s.owned?'仿真 · 底层控制':'仿真 · 观察':
    s.owner==='robot_remote'?'遥控端持有':'层级未确认')
  put('owner',stale?'—':sim?s.owned?'本地仿真台':'无':s.owner===''?'无':s.owner??'未知')
  put('motionTitle',sim?'台架':'动作 / 模式')
  put('motion',stale?'—':sim?'固定机身 · 无重力':(motion[s.motion]??s.motion??'未知')+' / '+(motion[s.mode]??s.mode??'未知'))
  put('sdkTitle',sim?'测试状态':'底层 SDK · is_enabled')
  put('sdk',stale?'—':sim?s.active!=null?'执行中':'空闲':yes(s.enabled,'已启用','已关闭'))
  put('estopTitle',sim?'仿真急停':'硬急停 / 软急停')
  put('estop',stale?'—':sim?s.stopped?'已锁止':'未触发':[s.hw,s.sw].map(x=>yes(x,'触发','未触发')).join(' / '))
  $('estop').classList.toggle('bad',!stale&&Boolean(s.hw||s.sw||s.stopped))
  $('loopback').hidden=!sim||Boolean(s.owned)
  $('loopback').disabled=pending||stale||s.stopped
  loopbackStatus(sim?s.loopback:null)
  if (sim) {
    $('switch').hidden=false
    put('switch',s.loopback?'断开 UDP 回环':s.owned?'释放仿真控制':'申请仿真底层控制')
    $('switch').disabled=pending||stale||s.stopped
    $('switch').classList.remove('release')
    $('requestStatus').hidden=$('sdkActions').hidden=$('sdkStatus').hidden=true
  } else if (!previewing()) control.refresh(s,stale)
  drive.refresh(s,stale,sim,pending,udp?.leaseFor(s.udp))
  wheelCheck(s,stale,sim?null:config.axes[selected].name,selected)
  $('send').disabled=!sim||pending||stale||!s.owned||s.stopped||s.active!=null
  put('send',!sim?'五参数仅供仿真':s.active!=null?'仿真执行中…':s.loopback?'通过 UDP 发送至仿真':'发送至仿真')
  put('tag',sim?'仅仿真':config.allowControl?'手动控制':config.stop?'可请求软急停':'实机只读')
  put('axisTitle',sim?'单轴控制':'单轴对照')
  $('reset').hidden=!sim
  $('reset').disabled=pending||stale
  $('fill').disabled=!sim||stale
  fields.forEach(([key])=>{$(key).disabled=!sim||stale})
  put('hint',sim?s.stopped?'急停已锁止。重置仿真台后需重新申请。':
    !s.owned?'可申请仿真控制，或连接 UDP 回环台架检查完整运动帧。两种方式均只在本机执行。':
    '仅驱动所选轴，其他轴固定。持续时间结束后冻结。增益为仿真值。':
    '控制权和 SDK 开关需分别操作。点动沿硬件原始方向，五参数自由编辑仅用于仿真。')
  put('age',sim?'Sim2Motor  /  MuJoCo':stale?'实机反馈无效':('最近接收 '+s.age+' ms 前 · 控制模式码 '+(s.control??'—')))
  put('safety',sim?'当前为独立仿真。仿真急停不会停止实机。':'网页不能替代机身急停。关闭页面不会停止实机。')
  udp?.refresh(s,offline,sim,selected)
  const warning=offline?'网页与服务连接中断，状态未知。':!sim&&stale?
    (s.disconnected?'SSH 已断开，请检查连接并重启服务。':'实机反馈缺失或过期。')+(s.q?' 画面已冻结。':''):
    s.stopped?'仿真已急停，控制权已释放。':s.hw||s.sw?'机器狗报告急停已触发，请现场确认。':''
  put('notice',warning)
  $('notice').hidden=!warning
}
async function poll(id){
  if (id!==pollId) return
  try {
    const resp=await fetch('/api/state/'+source,{signal:AbortSignal.timeout(1200)})
    if (!resp.ok) throw Error()
    const data=await resp.json()
    if (id!==pollId) return
    const first=!state?.q
    state=data
    lastUpdate=performance.now()
    if (first&&state.q&&simulated()) defaults()
    if (viewer) put('placeholder',state.q?'':'等待完整的 16 轴反馈')
    if (!simulated() && lastLive!==!state.stale) {
      lastLive=!state.stale
      event(lastLive?'已收到 16 轴实机反馈':'实机反馈不可用')
    }
    if (simulated()&&lastActive!=null&&state.active==null) event('仿真轴已停止 · '+title(lastActive))
    lastActive=state.active
    if (previewing()) {
      const p=data.prediction,t=performance.now()
      if (p?.status==='ok'){
        samples.push({t,measured:data.measured[selected],target:p.targets[selected]})
        samples=samples.filter(s=>t-s.t<=6000)
      } else samples=[]
    } else if (data.q&&!data.stale) {
      const t=performance.now()
      samples.push({t,q:data.q[selected],v:data.v[selected],effort:data.effort[selected]})
      samples=samples.filter(s=>t-s.t<=6000)
    }
    renderData()
  } catch {
    if (id===pollId && performance.now()-lastUpdate>1100) lastUpdate=0
  }
  if (id===pollId){
    controls()
    setTimeout(()=>poll(id),55)
  }
}
function show(next){
  if (source===next||pending) return
  source=next
  const preview=previewing()
  document.body.classList.toggle('previewing',preview)
  $('preview').classList.toggle('on',preview)
  $('policy').hidden=$('overlayControl').hidden=$('policyLegend').hidden=!preview
  const labels=preview?['实测','策略目标','目标 − 实测']:['角度 · rad','速度 · rad/s','力矩 · N·m']
  document.querySelectorAll('.trace .metrics small').forEach((el,i)=>el.textContent=labels[i])
  if (!preview) put('traceTitle',document.querySelector('.trace .on').textContent+'变化')
  $('comparison').hidden=simulated()
  $('params').hidden=!simulated()
  $('live').classList.toggle('on',!simulated()&&!preview)
  $('sim').classList.toggle('on',simulated())
  $('mapping').hidden=simulated()||preview||!config.mapping
  put('viewName',config.policyTrial?'/ 整机试验':preview?'/ 策略预览':simulated()?'/ 固定单轴台架':'/ 实机镜像')
  put('viewNote',preview?'实色为候选映射实测姿态，绿色为腿部目标。轮毂保留实测相位。':
    simulated()?'对膝初始姿态 · 固定机身及其余 15 轴':
    source==='raw'?'编码器原值直接显示 · 无零偏修正，不裁剪超限角度':'使用离线候选映射 · 仅改变模型显示，反馈保留原值')
  state=null; lastActive=null; lastView=null; lastLive=null
  samples=[]
  viewer?.clear()
  select(selected)
  event(config.policyTrial?'已开放整机实机试验 · 核对当前控制者':preview?'起身策略预览 · 只读，不发送指令':simulated()?'切至独立仿真台 · 与硬件隔离':
    source==='raw'?'实机镜像 · 使用编码器原值':'实机镜像 · 使用候选映射')
  poll(++pollId)
}
async function post(path, body={}){
  const result=await fetch('/api/'+path,{method:'POST',headers:{'Content-Type':'application/json','X-Panel-Token':config.token},
    body:JSON.stringify(body),keepalive:path==='udp/disconnect',signal:AbortSignal.timeout(3500)})
  if (!result.ok) throw Error()
  return result.json()
}
async function action(verb, message, command={}){
  if (!simulated() || (pending && verb!=='stop')) return
  pending=true
  controls()
  try {
    await post('sim/'+verb,command)
    if (verb==='reset') {drafts.clear();samples=[];state=null;viewer?.clear();lastView=null}
    event(message)
    await poll(++pollId)
  } catch { event('仿真操作未确认，请检查参数与控制状态。') }
  finally { pending=false;controls() }
}
async function init(){
  config=await (await fetch('/api/config')).json()
  control=createControl(config,post,event,metric)
  drive=createDrive(config,post,event,metric)
  if(config.udpPeer) udp=createUdp(config,post,event,motion)
  else createOfflineHistory(post)
  wheelCheck=createWheelCheck(event)
  selected=config.axes.findIndex(a=>a.name==='fl4_foot')
  axes()
  if(!config.udpPeer||config.policyTrial) policyCapture=createPolicyCapture(config,title,post,event)
  if (config.preview){
    renderPreview=createPreview(config,title,select,format)
    $('preview').onclick=()=>show('preview')
    $('overlay').onchange=renderData
  }
  if(config.policyTrial){
    $('live').hidden=$('sim').hidden=true
    put('preview','策略试验')
    document.querySelector('#policy .tag').textContent='原尺度预测 · 非发送值'
  }
  $('live').disabled=!config.live
  $('live').onclick=()=>show($('mapping').value)
  $('mapping').onchange=()=>show($('mapping').value)
  $('sim').onclick=()=>show('sim')
  $('testAxis').onclick=()=>show('sim')
  $('goSim').onclick=()=>{$('check').close();show('sim')}
  $('clear').onclick=()=>$('events').replaceChildren()
  $('loopback').onclick=()=>action('loopback','已连接本机 UDP 回环台架，仅在仿真中驱动电机')
  $('fill').onclick=()=>{drafts.delete(selected);defaults()}
  $('switch').onclick=()=>!simulated()?control.open(state||{},!state?.q||state.stale||performance.now()-lastUpdate>1100):
    state.owned?action('release','已释放仿真控制'):action('acquire','仿真已授予单轴控制')
  $('reset').onclick=()=>action('reset','仿真台已重置')
  $('stop').onclick=async()=>{
    if (config.policyTrial) return $('udpEnd').click()
    if (simulated()) return action('stop','仿真急停 · 已撤销模拟控制权')
    if (!config.stop||lastStop) return
    lastStop=true
    controls()
    put('stopResult','正在请求实机软急停，请立即确认现场状态。')
    event('请求实机软急停 · 请立即核实现场状态')
    let ack=false
    try {ack=(await post('live/stop')).ack} catch {}
    const text=ack?'软急停请求已应答，仍需现场核实停稳。':'未确认实机软急停，请立即使用机身急停！'
    event(text)
    lastStop=false
    controls()
    put('stopResult',text)
  }
  $('params').onsubmit=e=>{
    e.preventDefault()
    if (!simulated()||$('send').disabled) return
    const body={name:config.axes[selected].name}
    fields.forEach(([key])=>{body[key]=$(key).valueAsNumber})
    action('send','仿真 · '+title(selected)+' · '+fields.map(([key])=>key+'='+body[key]).join('  '),body)
  }
  const tab=k=>k==='effort'?$('trend-effort'):$(k)
  for(const key of ['q','v','effort']) tab(key).onclick=()=>{
    tab(channel).classList.remove('on')
    channel=key;tab(key).classList.add('on');put('traceTitle',tab(key).textContent+'变化');trace()
  }
  for(const key of ['rad','deg']) $(key).onclick=()=>{
    degrees=key==='deg'
    $('rad').classList.toggle('on',!degrees);$('deg').classList.toggle('on',degrees)
    renderData()
  }
  $('mapping').value=config.mapping?'mapped':'raw'
  lastUpdate=performance.now()
  show(config.preview?'preview':config.live?$('mapping').value:'sim')
  setInterval(controls,250)
  try {
    viewer=await createViewer(config.parts,select)
    renderData()
  } catch (err) {put('placeholder','三维加载失败，请检查 WebGL 2 和模型文件。');console.error(err)}
}
init().catch(err=>{put('placeholder','面板加载失败，请检查服务并刷新。');console.error(err)})
