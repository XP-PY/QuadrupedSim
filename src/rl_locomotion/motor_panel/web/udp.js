// Only the initiating page can renew a session. GET polling never starts one.
import {protection} from './drive.js'
import {createTrial,trialReasons} from './trial.js'
import {createCapture} from './capture.js'

const el=id=>document.getElementById(id)
const put=(id,value)=>{el(id).textContent=value}
const phases={
  ...trialReasons,
  idle:'未连接',pending:'等待握手应答',accepted:'握手通过，等待状态',streaming:'状态接收中',
  denied:'握手被拒绝',manual:'本地会话已结束',lost:'收到失权通知',owner_lost:'控制者已变化',
  owner_missing:'未观察到底层服务获权',page_timeout:'页面续期超时',state_timeout:'状态接收超时',
  ack_timeout:'握手应答超时',network:'UDP 通信失败',telemetry:'ROS 反馈缺失或过期',
  sdk:'底层 SDK 关闭',estop:'已报告急停'
}
const replies=['成功','SDK 未启用','设备型号未知','协议版本不匹配','已有连接','申请控制权失败']
const age=ms=>ms==null?'—':ms+' ms'
const fmt=n=>Number.isFinite(n)?n.toFixed(4):'—'

export function createUdp(config,post,event,motion){
  const trial=config.policyTrial?createTrial(config,post,event,disconnect):null
  const capture=trial?null:createCapture(post,event)
  const dialog=el('udpDialog'), start=el('udpStart'), end=el('udpEnd'), send=el('udpConfirm')
  el('udpDirect').hidden=!config.udpJog
  let latest, ticket, own, busy=false, renewing=false, renewAt=0, last=''
  put('udpPeer',config.udpPeer)
  put('udpTarget',config.udpPeer+' · ZSM-1 · 01.00.00')
  const rows=config.axes.map(axis=>{
    const row=el('udpRows').insertRow()
    for(let i=0;i<5;i++) row.insertCell()
    row.cells[0].textContent=axis.name
    return row
  })

  function validate(){
    const valid=ticket && ticket===latest?.ticket && !busy
    el('udpChanged').hidden=Boolean(valid)
    send.disabled=!valid
  }
  start.onclick=()=>{
    if(!latest?.ticket||busy) return
    ticket=latest.ticket
    validate()
    dialog.showModal()
  }
  el('udpCancel').onclick=()=>dialog.close()
  dialog.onclose=()=>{ticket=null;send.disabled=true}
  send.onclick=async()=>{
    validate()
    if(!dialog.open||send.disabled) return
    const body={ticket,confirm:true}
    busy=true
    start.disabled=el('sim').disabled=el('testAxis').disabled=true
    dialog.close()
    try {
      own=await post('udp/start',body)
      renewAt=0
      event('已提交 UDP 握手，请核对应答及 ROS 控制者')
    } catch { event('握手请求未确认，请先核对控制者，勿重复提交') }
    finally { busy=false }
  }
  function disconnect(attempt){
    // Discard this lease before the next poll can renew the outgoing session.
    if(own?.attempt===attempt) own=null
    return post('udp/disconnect',{attempt})
  }
  end.onclick=async()=>{
    if(!latest?.active||busy) return
    busy=true
    end.disabled=true
    try {
      await disconnect(latest.attempt)
      event('已请求结束 UDP 会话，请检查控制者及现场遥控响应')
    } catch { event('断开请求未确认，请立即核对现场') }
    finally { busy=false }
  }
  function renew(u){
    if(!own||own.attempt!==u.attempt) return
    if(!u.active){own=null;return}
    if(renewing||performance.now()<renewAt) return
    renewing=true
    renewAt=performance.now()+500
    const {lease}=own
    post('udp/renew',{lease}).catch(()=>{
      if(own?.lease===lease) event('页面续期未确认，请检查会话与现场状态')
    }).finally(()=>{renewing=false})
  }
  function compare(s,u,selected,offline){
    if(!el('udpCompare').open) return
    const live=!offline&&!s.stale&&u.active&&u.rows&&u.stateAge<=300
    const info='UDP / ROS / 差值（UDP − ROS） · 两路为最近接收的独立样本，未经时间同步'
    put('udpSample',(live?info:'暂无可对照的新鲜反馈')+' · 序号 '+(u.seq??'—')+
      ' · 拒收 '+(u.rejected??0)+' 帧 · ROS 距接收 '+age(s.age))
    const fields=['q','v','effort']
    rows.forEach((row,i)=>{
      row.classList.toggle('selected',i===selected)
      const values=u.rows?.[i]
      fields.forEach((key,j)=>{
        const udp=values?.[j], ros=s[key]?.[i]
        row.cells[j+1].textContent=live?[fmt(udp),fmt(ros),fmt(udp-ros)].join(' / '):'—'
      })
      row.cells[4].textContent=live?(values[5]?'是':'否'):'—'
    })
  }
  function refresh(s,offline,sim,selected){
    el('udpBox').hidden=sim
    if(sim) return
    const u=s.udp||{}
    if(!offline&&u.attempt) renew(u)
    latest=offline?{attempt:u.attempt,active:u.active}:u
    start.disabled=busy||!latest.ticket
    end.disabled=busy||!u.active
    el('switch').hidden=true
    if(busy||u.active||(own&&!u.attempt)) el('sim').disabled=el('testAxis').disabled=el('goSim').disabled=true
    if(dialog.open) validate()
    put('tag',config.udpJog?'UDP · 实机点动':'UDP 会话 · 无电机指令')
    put('hint',config.udpJog?'实机使用原始编码器坐标。点动会同时向所有关节发帧，无法维持承重姿态。':
      '此模式只允许 UDP 握手、心跳和断开。ROS 仅用于读取反馈。')
    if(!offline&&!s.stale&&s.owner==='robot_lowlevel_server') put('mode','底层服务持有')
    const phase=offline?'面板连接中断':phases[u.phase]||'等待面板'
    put('udpPhase',phase)
    el('udpPhase').className='dot '+(offline?'bad':u.phase==='streaming'?'ok':u.phase==='idle'?'':'caution')
    put('udpAck',u.ack==null?'—':u.ack+' '+(replies[u.ack]||'未知')+' / '+age(u.rtt))
    put('udpBeat',u.beats==null?'—':u.beats+' / '+(offline?'—':age(u.beatAge)))
    put('udpCount',u.states==null?'—':u.states+' / '+(offline?'—':age(u.stateAge)))
    const owner=offline||s.stale?'未知':u.active?
      (s.owner==='robot_lowlevel_server'?'已上报底层服务':'等待底层服务获权'):
      !u.attempt?(s.owner||'—'):!u.observed?'等待新上报':s.owner==='robot_remote'?'已上报遥控端':'未恢复至遥控端'
    put('udpOwner',owner)
    const reason=protection(u.blockDetail)||phases[u.blocked]||protection(u.detail)||''
    put('udpMotion','动作 '+(motion[s.motion]??'未知')+'（motion_id='+(s.motion??'—')+'）')
    start.title=reason
    put('udpBlock',!offline&&!u.active&&reason?(u.blocked?'握手条件未满足 · ':'上次中断 · ')+reason:'')
    const note=offline?'状态未知，请立即核对现场。':trial?
      '握手可能导致整机失去支撑。按住才发送，松手或到时停发并尝试断开。断开不保证制动或恢复遥控。':config.udpJog?
      (u.disconnectSent?'已发送断开帧，请核对遥控响应。':'')+
      '已开放实机点动。握手可能接管整机，点动会使其余 15 轴失去主动支撑。':
      u.active?
      '不发送电机指令，无法保持姿态。请用“主动断开”结束会话。':
      [u.disconnectSent?'断开帧已交给本机网络。':'',u.attempt?'请核实控制者和遥控响应。':'握手可能转移整机控制权。'].join(' ')
    put('udpNote',note)
    const change=[phase,u.ack,owner].join('/')
    if(u.attempt && change!==last) event('UDP · '+phase+' · '+owner)
    last=change
    const lease=own?.attempt===u.attempt?own?.lease:null
    capture?.(u,offline,lease)
    trial?.(s,offline,lease,selected)
    compare(s,u,selected,offline)
  }
  return {refresh,leaseFor:u=>u?.active&&u.attempt===own?.attempt?own?.lease:null}
}
