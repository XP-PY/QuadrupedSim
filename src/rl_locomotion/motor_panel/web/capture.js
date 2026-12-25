// The browser requests recordings and renders previews. Sampling stays on the host.
import {describeTarget,profileTitle,protection} from './drive.js'

const el=id=>document.getElementById(id)
export const phases={starting:'正在准备',recording:'采集中',saving:'正在保存',saved:'已保存',error:'保存异常'}
export const outcome={manual_stop:'主动停止采集',manual:'主动断开会话',shutdown:'面板退出',
  incomplete:'文件未正常结束',overflow:'写入队列已满',page_timeout:'页面续期超时',
  state_timeout:'反馈超时',telemetry:'遥测中断',lost:'失权',owner_lost:'控制者变化',estop:'急停'}
const jogPhase={finished:'完成',stopped:'提前停止',interrupted:'中断',partial:'采集中途结束',running:'记录未结束'}
const quantity=j=>j.field==='velocity'?'rad/s':'rad'
const fmt=n=>Number.isFinite(n)?n.toFixed(3):'—'

export function draw(canvas,data){
  const w=canvas.clientWidth,h=canvas.clientHeight,ratio=window.devicePixelRatio||1
  if(!w||!h) return
  const ctx=canvas.getContext('2d')
  canvas.width=w*ratio
  canvas.height=h*ratio
  ctx.scale(ratio,ratio)
  const goals=data.targets??data.commands
  const sent=data.sent??[]
  const points=[...goals,...data.states,...sent].filter(p=>Number.isFinite(p[1]))
  if(!points.length) return
  const times=points.map(p=>p[0]),values=points.map(p=>p[1])
  const a=Math.min(0,...times),b=Math.max(0.01,...times)
  const low=Math.min(...values),high=Math.max(...values),pad=Math.max(0.001,(high-low)*0.1)
  const x=t=>63+(w-88)*(t-a)/(b-a)
  const y=v=>10+(h-38)*(high+pad-v)/(high-low+2*pad)
  ctx.font='11px monospace'
  ctx.fillStyle='#62748e'
  ctx.textBaseline='middle'
  for(let i=0;i<=4;i++){
    const value=high+pad-(high-low+2*pad)*i/4
    ctx.fillText(fmt(value),0,y(value))
    ctx.fillStyle='#dfe7f3'
    ctx.fillRect(x(a),y(value),x(b)-x(a),1)
    ctx.fillStyle='#62748e'
  }
  ctx.textAlign='center'
  const steps=w<500?3:6
  for(let i=0;i<=steps;i++){
    const t=a+(b-a)*i/steps
    ctx.fillText(t.toFixed(2),x(t),h-10)
  }
  ctx.fillRect(x(0),10,1,h-38)
  for(const [rows,color] of [[goals,data.targets?'#00815e':'#c56712'],[data.states,'#2063eb'],[sent,'#c56712']]){
    ctx.beginPath()
    rows.forEach(([t,v],i)=>{
      if(!Number.isFinite(v)) return
      if(!i||!Number.isFinite(rows[i-1][1])||t-rows[i-1][0]>Math.max(0.05,(b-a)/600)) ctx.moveTo(x(t),y(v))
      else ctx.lineTo(x(t),y(v))
    })
    ctx.lineWidth=2
    ctx.strokeStyle=color
    ctx.stroke()
    if(rows.length===1&&Number.isFinite(rows[0][1])){
      ctx.fillStyle=color
      ctx.fillRect(x(rows[0][0])-2,y(rows[0][1])-2,4,4)
    }
  }
}

function historyView(post){
  const history=el('captureHistory'),trials=el('captureTrials'),pulses=el('captureJogs')
  const summary=el('captureSummary'),detail=el('captureDetail'),plot=el('capturePlot')
  const canvas=el('captureChart')
  const read=body=>post('udp/capture/review',body)
  let version=0,jogs=[],data=null
  new ResizeObserver(()=>{if(data&&!plot.hidden) draw(canvas,data)}).observe(canvas)
  async function curve(){
    const id=++version,j=jogs[pulses.selectedIndex]
    plot.hidden=true
    if(!j) return
    detail.textContent=profileTitle(j.profile)+' · '+(jogPhase[j.phase]||j.phase)+(j.fault?' · '+(j.fault_detail?protection(JSON.parse(j.fault_detail)):j.fault):'')+
      (j.ff_per_rad_s?' · 前馈系数 '+Number(j.ff_per_rad_s.toPrecision(7)):'')+
      ' · 已发送 '+(j.sent??'—')+' 帧（零增益 '+(j.releases??'—')+
      '） · 反馈峰值 '+fmt(j.peak_speed)+' rad/s · 位移峰值 '+fmt(j.peak_travel)+' rad'
    if(j.end_ns==null) return
    try {
      const result=await read({name:trials.value,jog:j.id})
      if(id!==version) return
      data=result
      detail.textContent+=data.peakTarget?' · 已发峰值帧 #'+data.peakTarget.seq+'（不含零增益帧） · '+
        describeTarget(data.peakTarget):' · 无有效运动帧 · Kp '+j.kp+' · Kd '+j.kd
      if(!data.commands.length&&!data.states.length){
        detail.textContent+=' · 没有可绘制的样本'
        return
      }
      el('captureUnits').textContent=j.field==='velocity'?'轮速 · rad/s':'编码器角度 · rad'
      plot.hidden=false
      draw(canvas,data)
    } catch {if(id===version) detail.textContent+=' · 无法读取曲线'}
  }
  async function load(reload,preferred){
    const id=++version
    plot.hidden=pulses.hidden=true
    detail.textContent=''
    summary.textContent='正在读取实验记录…'
    summary.className=''
    try {
      if(reload){
        const {names}=await read({})
        if(id!==version) return
        const selected=preferred||trials.value
        trials.replaceChildren(...names.map(n=>new Option(n+'.sqlite3',n)))
        if(names.includes(selected)) trials.value=selected
      }
      if(!trials.value){summary.textContent='暂无已保存的实验。';return}
      const result=await read({name:trials.value})
      if(id!==version) return
      const t=result.trial
      jogs=result.jogs
      summary.className=['incomplete','overflow'].includes(t.outcome)?'bad':''
      summary.textContent=[new Date(t.started_utc).toLocaleString('zh-CN',{hour12:false}),t.note,
        outcome[t.outcome]||t.outcome,t.duration_ns!=null?(t.duration_ns/1e9).toFixed(2)+' s':'',
        '指令 '+t.commands+' 帧','反馈 '+t.states+' 帧','拒收 '+t.rejected+' 帧',
        '反馈最大间隔 '+fmt(t.max_state_gap_ns/1e6)+' ms'].filter(Boolean).join(' · ')
      pulses.replaceChildren(...jogs.map(j=>new Option('#'+j.id+' · '+j.axis+' · '+
        (j.delta>0?'+':'')+j.delta+' '+quantity(j)+' · '+j.duration_s+' s',j.id)))
      pulses.hidden=!jogs.length
      if(jogs.length){pulses.selectedIndex=jogs.length-1;await curve()}
      else detail.textContent='这段记录没有点动。'
    } catch {if(id===version) summary.textContent='无法读取实验，请检查采集文件是否完整。'}
  }
  let latest
  history.ontoggle=()=>{if(history.open) load(true,latest)}
  el('captureRefresh').onclick=()=>load(true)
  trials.onchange=()=>{latest=trials.value;load(false)}
  pulses.onchange=curve
  return name=>{
    latest=name
    if(history.open) load(true,name)
  }
}

export function createOfflineHistory(post){
  el('events').after(el('captureHistory'))
  historyView(post)
}

export function createCapture(post,event){
  const start=el('captureStart'),stop=el('captureStop'),note=el('captureNote')
  const phase=el('capturePhase'),stats=el('captureStats'),error=el('captureError')
  const saved=historyView(post)
  let lease,trial,busy=false,last=''
  async function submit(begin){
    if(busy||!lease) return
    busy=start.disabled=stop.disabled=true
    error.textContent=''
    try {
      await post('udp/capture/'+(begin?'start':'stop'),begin?{lease,note:note.value}:{lease,name:trial})
    } catch {error.textContent='采集请求未确认，请核对会话和当前采集状态。'}
    finally {busy=false}
  }
  start.onclick=()=>submit(true)
  stop.onclick=()=>submit(false)
  return (u,offline,ownerLease)=>{
    const c=u.capture,active=['starting','recording'].includes(c?.phase)
    const locked=active||c?.phase==='saving'
    lease=!offline&&u.active?ownerLease:null
    trial=c?.name
    start.disabled=busy||locked||!lease||u.phase!=='streaming'||Boolean(u.jog?.active)
    stop.disabled=busy||!active||!lease
    note.disabled=busy||locked
    phase.textContent=offline?'连接中断':phases[c?.phase]||'未采集'
    phase.className='dot '+(offline||c?.error?'bad':active?'ok':'')
    const hint=offline?'请核对面板连接。':active?'停止采集不会停止点动或断开会话。':
      !lease?'握手后由发起页面采集。':u.jog?.active?'本次点动结束后可开始采集。':
      '可连续记录多次点动和静止反馈。'
    stats.textContent=(c?[c.seconds.toFixed(1)+' s','点动 '+c.jogs+' 次','指令 '+c.commands+' 帧',
      '反馈 '+c.states+' 帧','拒收 '+c.rejected+' 帧','最大间隔 '+c.gapMs+' ms',
      c.phase==='saved'?c.name+'.sqlite3':''].filter(Boolean).join(' · ')+'　':'')+hint
    const key=trial+'/'+c?.phase
    if(!offline&&c&&key!==last){
      last=key
      if(c.phase==='saved'){
        event('已保存电机数据 · '+c.name+'.sqlite3')
        saved(c.name)
      } else if(c.phase==='error'){
        error.textContent=c.error==='overflow'?'采集写入队列已满，记录不完整。':'保存失败，请检查磁盘空间和目录权限。'
        event(error.textContent)
      } else if(c.phase==='recording'){
        error.textContent=''
        event('开始采集 16 轴 UDP 指令与反馈 · '+c.name)
      }
    }
  }
}
