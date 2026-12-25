// Control goals and SDK writes require separate, single-use RK confirmations.
const el=id=>document.getElementById(id)
const phases={
  idle:'未申请', requesting:'等待 Action 应答', accepted:'已受理，等待获权反馈',
  rejected:'申请被拒绝', blocked:'条件已变化，未发送', canceling:'正在请求撤销',
  cancel_pending:'已请求撤销，等待目标应答', cancel_rejected:'撤销被拒绝，请核对控制者',
  canceled:'Action 已取消', aborted:'Action 已中止', ended:'Action 已结束',
  unknown:'结果未知，请立即核对现场与控制者'
}
const flag=value=>value===false?'未触发':value===true?'已触发':'未知'
const sdkValue=value=>value===true?'已启用':value===false?'已关闭':'未知'

function createSdk(config,post,event,metric){
  const dialog=el('sdkDialog'), confirm=el('confirmSdk'), send=el('sendSdk')
  const enable=el('enableSdk'), disable=el('disableSdk')
  let sdk=null, enabled=null, selected=null, waiting=null, last='', submitting=false
  function validate(){
    const valid=selected && selected.ticket===sdk?.ticket && !submitting
    if (!valid) confirm.checked=false
    el('sdkBlock').hidden=Boolean(valid)
    confirm.disabled=!valid
    send.disabled=!valid||!confirm.checked
  }
  function open(target){
    if (!sdk?.ticket||waiting||submitting) return
    selected={ticket:sdk.ticket,enabled:target}
    confirm.checked=false
    const verb=target?'使能':'关闭'
    el('sdkDialogTitle').textContent=verb+'底层 SDK'
    el('sdkDetails').replaceChildren()
    metric('sdkDetails','当前 is_enabled',sdkValue(enabled))
    metric('sdkDetails','set_enable 请求',target?'data = true':'data = false')
    send.textContent='确认'+verb+'底层 SDK'
    validate()
    dialog.showModal()
  }
  enable.onclick=()=>open(true)
  disable.onclick=()=>open(false)
  el('closeSdk').onclick=()=>dialog.close()
  confirm.onchange=validate
  dialog.onclose=()=>{selected=null;confirm.checked=false;send.disabled=true}
  send.onclick=async()=>{
    validate()
    if (!dialog.open||send.disabled) return
    const body={...selected,confirm:true}
    waiting=body.ticket
    submitting=true
    dialog.close()
    try {
      await post('live/set_enable',body)
      event('已转交 set_enable('+body.enabled+')，请核对回读')
    } catch {
      waiting=null
      event('设置请求未确认，请先检查 is_enabled 和服务应答')
    } finally {submitting=false}
  }
  return function refresh(s,stale){
    sdk=stale?null:s.request?.sdk
    enabled=stale?null:s.enabled
    if (sdk && sdk.attempt===waiting) waiting=null
    const pending=Boolean(waiting||submitting||sdk?.phase==='pending')
    el('sdkActions').hidden=!config.allowControl
    enable.disabled=disable.disabled=!sdk?.ticket||pending
    if (dialog.open) validate()
    const replies={pending:'等待服务应答',success:'服务返回成功',failed:'服务返回失败',
      blocked:'条件变化，未发送',unknown:'应答未知，请核实现场'}
    const verified=sdk?.phase==='success' && enabled===sdk.target
    const result=enabled==null?'回读未知':enabled===sdk?.target?'回读一致':'回读与目标不一致'
    const text=waiting?'等待 set_enable 请求反馈':sdk && sdk.phase!=='idle'?
      ['set_enable('+sdk.target+')',replies[sdk.phase],sdk.message,
        sdk.phase==='pending'?'':'is_enabled '+sdkValue(enabled),
        sdk.phase==='success'?result:''].filter(Boolean).join(' · '):
      config.allowControl && sdk && !sdk.available?'set_enable 服务未就绪':''
    el('sdkStatus').textContent=text
    el('sdkStatus').hidden=!text
    el('sdkStatus').classList.toggle('verified',verified&&!waiting)
    if (text && text!==last) event(text)
    last=text
    return pending
  }
}

export function createControl(config,post,event,metric){
  let ticket=null, submitting=false, last='', waiting=null, attempt=null
  const refreshSdk=createSdk(config,post,event,metric)
  const dialog=el('check'), confirm=el('confirmControl'), apply=el('applyControl')
  el('close').onclick=()=>dialog.close()
  dialog.onclose=()=>{confirm.checked=false;apply.disabled=true}
  confirm.onchange=()=>{apply.disabled=!confirm.checked||!ticket||submitting}
  apply.onclick=async()=>{
    if (!dialog.open||!confirm.checked||!ticket||submitting) return
    submitting=true
    waiting=ticket
    dialog.close()
    try {
      await post('live/apply',{ticket,confirmHighPriority:true,manualRelease:true})
      event('已转交高优先级申请，等待机器狗反馈')
    } catch {
      waiting=null
      event('申请未确认，请检查接管条件和当前控制者，勿重复发送')
    } finally {
      submitting=false
    }
  }
  function describe(r){
    if (!r) return config.allowControl?'反馈未知':'未开放'
    const evidence=r.lost?(r.granted?'已获权后失权':'收到失权反馈'):r.granted?'收到获权反馈':''
    if (r.phase==='accepted' && evidence) return evidence+' · 目标有效'
    return [evidence,r.cancel_reason==='manual'?'手动撤销':'',phases[r.phase]||'状态未知'].filter(Boolean).join(' · ')
  }
  function refresh(s,stale){
    const r=stale?null:s.request
    const sdkPending=refreshSdk(s,stale)
    if (r && r.attempt===waiting) waiting=null
    if (r) attempt=r.busy?r.attempt:null
    else if (s.pendingAttempt) attempt=s.pendingAttempt
    const status=waiting?'等待本次申请反馈':describe(r)
    const active=Boolean(attempt||waiting)
    const own=Boolean(r && s.owner===r.name)
    const releasing=['cancel_pending','canceling'].includes(r?.phase)
    const changed=Boolean(r && (r.phase!=='idle'||own) && !waiting)
    const note=active&&!releasing?'请在退出前手动撤销':
      own?'控制者仍为本面板，请核实现场':'请核对当前控制者'
    const message=r?.message?.includes('Control Hb timeout')?'控制心跳超时，固件已中止本次控制。'+r.message:r?.message
    const text=changed?[status,message,note].filter(Boolean).join(' · '):
      active?'申请状态待确认，面板不会自动撤销，请核对现场状态':''
    el('requestStatus').textContent=text
    el('requestStatus').hidden=!text
    if (text && text!==last) event(text)
    last=text
    el('switch').textContent=releasing?'正在撤销…':active?'撤销底层控制申请':
      config.allowControl?'申请底层控制':'检查底层接管条件'
    el('switch').classList.toggle('release',active)
    el('switch').disabled=submitting||releasing||Boolean(active&&s.disconnected)
    el('sim').disabled=el('testAxis').disabled=el('goSim').disabled=active||own||submitting||sdkPending
    el('readiness').replaceChildren()
    metric('readiness','实机控制申请',status)
    metric('readiness','set_enable',!config.allowControl?'未开放':stale?'未知':r?.sdk?.available?'可手动设置':'未就绪')
    metric('readiness','ROS 关节指令',!config.jointTopics?'未配置输出':stale?'未知':s.drive?.active?'点动中':s.drive?.ticket?'可点动':'未就绪')
    if (config.udpPeer) metric('readiness','UDP 关节指令',!config.udpJog?'未开放':stale?'未知':
      s.udp?.jog?.active?'点动中':s.udp?.jog?.ticket?'可点动':'未就绪')
    metric('readiness','实机软急停',config.stop?'可请求 · 未验证':'未接入')
    if (r?.granted && !r.lost && own && r.busy) el('mode').textContent='底层 · 面板获权'
    if (ticket!==r?.ticket) confirm.checked=false
    ticket=r?.ticket
    if (!dialog.open) return
    const reasons=[]
    if (!config.allowControl) reasons.push('本次启动未添加 --allow-control-request')
    if (stale) reasons.push('实机数据过期或未连接')
    else {
      if (s.motion!==4 || (r&&!r.quiet)) reasons.push('需卧倒并保持静止')
      if (!['','robot_remote'].includes(s.owner)) reasons.push('控制者未知或已有其他控制者')
      if (config.allowControl&&!r?.available) reasons.push('Action 服务未就绪')
    }
    el('checks').replaceChildren()
    metric('checks','控制者',stale?'未知':s.owner===''?'无':s.owner??'未知')
    metric('checks','底层开关（is_enabled）',stale?'未知':sdkValue(s.enabled))
    metric('checks','硬急停 / 软急停（仅显示）',stale?'未知':flag(s.hw)+' / '+flag(s.sw))
    if (r) {
      metric('checks','申请者',r.name)
      metric('checks','控制层级 / 优先级',`LOW_LEVEL · ${r.level} / HIGH · ${r.priority}`)
      metric('checks','Action 服务',r.available?'已发现':'未发现')
    }
    const ready=Boolean(ticket&&!reasons.length&&!active&&!own&&!submitting)
    el('blockReason').textContent=ready?'':'未发送。'+(reasons.join('，')||'等待可申请状态')
    el('confirmRow').hidden=!ready
    if (!ready) confirm.checked=false
    apply.disabled=!ready||!confirm.checked
  }
  async function open(s,stale){
    if (submitting) return
    if (attempt||waiting){
      submitting=true
      try {
        await post('live/cancel',{attempt:waiting||attempt})
        event('已请求撤销本次申请，请核对 Action 结果和控制者')
        waiting=null
      } catch {event('撤销请求未确认，请立即核实现场')}
      finally {submitting=false}
      return
    }
    dialog.showModal()
    refresh(s,stale)
  }
  return {refresh,open}
}
