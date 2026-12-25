// A fresh handshake and a live primary pointer are required for each attempt.
import {describeTarget,protection} from './drive.js'

const el=id=>document.getElementById(id)
const fmt=n=>Number(n.toPrecision(6))
export const trialReasons={
  capture:'需先开始策略采集',sdk:'底层 SDK 未使能',observation:'等待有效关节与 IMU 观测',
  ownership:'核对当前控制者',hold_timeout:'按住信号超时',decision_timeout:'连续 100 ms 无可用决策',
  limit:'触发电机限位',feedback:'UDP 反馈过期',sensor_status:'电机故障或失能',
  complete:'试验结束',invalid:'策略指令无效',session:'等待会话就绪'
}

export function createTrial(config,post,event,disconnect){
  const mode=el('trialMode'),hold=el('trialHold')
  const percent=el('trialPercent'),seconds=el('trialSeconds'),span=el('trialSpan')
  const modes=config.policyTrial,dt=1/config.preview.hz
  const labels=Object.fromEntries(Array.from(mode.options,o=>[o.value,o.textContent]))
  percent.value=modes.custom.scale*100
  seconds.value=modes.custom.seconds
  span.value=modes.custom.span
  el('policyTrial').hidden=false
  el('captureBox').hidden=true
  el('udpPrecautions').textContent='确认目标正确，整机已独立防跌并能限制意外移动，运动范围内无人，现场急停和恢复方式已验证。握手不执行策略。'
  let latest,active,attempt

  function frameCount(p){
    return Math.max(1,Math.floor(p.seconds/dt+1e-9))
  }
  function settings(){
    if(mode.value!=='custom') return modes[mode.value]
    return {scale:percent.valueAsNumber/100,seconds:seconds.valueAsNumber,span:span.valueAsNumber}
  }
  function error(p){
    if(mode.value!=='custom') return ''
    if(!Number.isFinite(p.scale)||p.scale<=0) return '输出比例须为正数，单位为 %。'
    if(!Number.isFinite(p.seconds/dt)||p.seconds<=0) return '执行时间须为正数，单位为秒。'
    if(!Number.isFinite(p.span)||p.span<=0) return '最大累计偏移须为正数，单位为 rad。'
    return ''
  }
  function ready(){
    return !error(settings())&&latest?.lease&&latest.ticket&&latest.record&&!latest.running
  }
  function display(){
    // Other tabs display the active trial without overwriting their local drafts.
    const observing=Boolean(latest?.running&&!active)
    const selected=observing?latest.mode:mode.value
    const preset=observing?latest.settings:active?.settings||settings()
    const problem=observing?'':error(preset)
    const step=config.preview.legScale*preset.scale
    mode.hidden=observing
    el('trialCustom').hidden=observing||selected!=='custom'
    el('trialError').textContent=problem
    const frames=frameCount(preset)
    el('trialScale').classList.toggle('caution',preset.scale>1)
    el('trialScale').textContent=problem?'':fmt(preset.scale*100)+'%'+(preset.scale>1?'（超过训练尺度）':'')+
      ' · '+fmt(frames*dt)+' s · '+frames+' 帧 · 腿每帧 ±'+fmt(step)+' rad'+
      (selected==='getup'?'':' · 相对起点 ±'+(preset.span??fmt(step))+' rad')+
      ' · 轮速 ±'+fmt(config.preview.wheelScale*preset.scale)+' rad/s'
    mode.disabled=percent.disabled=seconds.disabled=span.disabled=Boolean(active||latest?.running)
    hold.disabled=!active&&!ready()
    el('viewport').classList.toggle('paused',Boolean(active||latest?.running))
    hold.classList.toggle('held',Boolean(active))
    hold.textContent=active?'执行中 · 松手停发':(observing?'执行中 · ':'按住执行')+labels[selected]
  }
  mode.onchange=percent.oninput=seconds.oninput=span.oninput=display

  function clearHold(){
    clearTimeout(active?.timer)
    active=null
    display()
  }
  function release(){
    const op=active
    if(!op) return
    latest.lease=null
    clearHold()
    disconnect(op.attempt).catch(()=>{
      if(latest?.running) event('断开未确认，请立即核实现场状态')
    })
  }
  function fail(op){
    if(active!==op) return
    event('未确认按住请求，已请求断开。请核对现场状态。')
    release()
  }
  async function renew(op){
    if(active!==op) return
    if(document.hidden||!hold.hasPointerCapture(op.pointer)) return release()
    try{
      await post('policy/trial/hold',{mode:op.mode,lease:op.lease})
      op.started??=performance.now()
      // The last renewal already covers the remaining window. Do not renew a closed session.
      const remaining=frameCount(op.settings)*dt*1000-(performance.now()-op.started)
      if(active===op&&remaining>115) op.timer=setTimeout(()=>renew(op),45)
    } catch {fail(op)}
  }
  hold.onpointerdown=async e=>{
    if(active||!ready()||!e.isPrimary||e.button!==0||!e.isTrusted) return
    e.preventDefault()
    hold.setPointerCapture(e.pointerId)
    const op=active={...latest,pointer:e.pointerId,attempt,mode:mode.value,settings:settings()}
    display()
    try {
      await post('policy/trial/start',{lease:op.lease,ticket:op.ticket,mode:op.mode,
        record:op.record,
        ...(op.mode==='custom'?{settings:op.settings}:{})})
      await renew(op)
    } catch {fail(op)}
  }
  hold.onpointerup=hold.onpointercancel=hold.onlostpointercapture=e=>{
    if(active?.pointer===e.pointerId) release()
  }
  hold.oncontextmenu=e=>e.preventDefault()
  window.addEventListener('blur',release)
  window.addEventListener('pagehide',release)
  document.addEventListener('visibilitychange',()=>{if(document.hidden) release()})

  return (s,offline,lease,selected)=>{
    const u=s.udp||{}, t=u.trial||{}
    el('stopText').textContent='停发并断开'
    el('stop').disabled=!u.active
    el('safety').textContent='网页仅请求停发和断开。现场急停与整机防跌必须持续可用。'
    if(attempt!==u.attempt||!u.active||offline){
      if(active){
        if(offline&&u.active) release()
        else clearHold()
      }
      attempt=u.attempt
    }
    latest={...t,lease:offline?null:lease,record:s.policyCapture?.name}
    display()
    const problem=(u.active&&protection(t.detail))||trialReasons[t.blocked]||t.blocked
    const message=offline?'连接中断，请核对现场':t.running?'按住期间运行，到时自动停发':
      u.active&&!lease?'仅握手页面可操作':problem||(!u.active?'请确认现场条件后握手':error(settings())||'按住执行所选档位，松手停发')
    el('trialStatus').textContent=[message,!u.active&&t.detail?'上次中断 '+protection(t.detail):'',
      t.mode?(u.active?'':'上次')+labels[t.mode]+' 已发 '+t.count+' / '+t.settings.frames+' 帧':''].filter(Boolean).join(' · ')
    const target=t.last?.targets[selected]
    el('trialLast').textContent=target?'最近发送 #'+t.last.seq+' · '+config.axes[selected].name+' · '+
      describeTarget({position:target[0],velocity:target[1],effort:target[2],kp:target[3],kd:target[4]}):
      '尚未发送电机指令。下方绿色轮廓与曲线显示原尺度预测。'
  }
}
