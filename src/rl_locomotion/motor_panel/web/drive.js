// Each transport has a fixed route. A simulated command never becomes a hardware one.
const el=id=>document.getElementById(id)
const profileNames={sport:'对膝 · sport',crawl:'匍匐 · crawl',knee_same:'同膝 · knee_same',
  drive:'驱动 · drive',hold:'保持 · hold'}
export const profileTitle=key=>profileNames[key]||key||'旧版点动'
const compact=n=>Number(n.toPrecision(7)).toString()
export function describeTarget(t){
  return 'q '+compact(t.position)+' rad · v '+compact(t.velocity)+' rad/s · 前馈 '+compact(t.effort)+
    ' N·m · Kp '+t.kp+' · Kd '+t.kd
}
const reasons={
  ownership:'未持有底层控制权',sdk:'底层 SDK 未使能或开关状态未确认',
  feedback:'需卧倒、反馈正常且无故障或急停报告',moving:'需静止后再点动',
  sensor_status:'关节未使能、报告故障、有诊断文字或状态不完整',
  reference:'缺少新鲜完整的 16 轴 JointCommand 参考帧',clock:'参考帧与关节反馈时间不一致',
  endpoints:'需唯一参考源、唯一输出发布者及匹配的接收端'
}
const phases={running:'点动中',finished:'已结束',stopped:'已停止',interrupted:'输出已中断',blocked:'未发送'}
const udpReasons={
  session:'等待握手及状态帧',ownership:'未持有控制权',sdk:'底层 SDK 关闭',
  telemetry:'ROS 反馈缺失或过期',feedback:'UDP 反馈超时',estop:'急停',
  sensor_status:'电机故障或失能',limit:'物理限位',manual:'已主动断开',lost:'已失权',
  owner_lost:'控制者变化',network:'UDP 通信失败',page_timeout:'页面失联',state_timeout:'反馈中断',
  mismatch:'UDP 与 ROS 角度差过大',travel:'旧版运动检查',timing:'旧版调度超时'
}
const fields={target_position:'目标角度',position:'反馈角度',target_speed:'目标峰值速度',
  probe_delta:'单帧目标与当前角度差',difference:'角度差',speed:'反馈速度',predicted:'估算指令力矩',effort:'上报力矩',enabled:'使能位',error_code:'故障码',
  hw:'硬急停',sw:'软急停',motion:'急停动作',sdk:'SDK 使能',udp_age:'UDP 反馈间隔',
  ros_age:'ROS 反馈间隔',owner:'控制者',owner_wait:'等待获权',page_age:'页面续期间隔',
  ack_age:'握手等待',motor_status:'电机状态',status:'通信状态',session:'会话状态'}
export function protection(d){
  if(!d) return ''
  const fmt=n=>typeof n==='number'?compact(n):n??'未知'
  const number=['speed','target_speed','predicted','effort','udp_age','ros_age','page_age','owner_wait','ack_age','difference','probe_delta']
  const limit=Array.isArray(d.limit)?'范围 ['+d.limit.map(fmt).join(', ')+']':
    (number.includes(d.field)?'上限 ':'要求 ')+fmt(d.limit)
  const reason=d.reason==='limit'&&['position','target_position'].includes(d.field)?
    '位置软限位':udpReasons[d.reason]||d.reason
  return [d.axis,reason,(fields[d.field]||d.field)+' '+fmt(d.value)+' '+d.unit,
    limit+' '+d.unit].filter(Boolean).join(' · ')
}

function describeInterfaces(graph){
  if (!graph) return '等待接口检查'
  const commands=graph.commands.map(t=>t.topic+' · 发布 '+t.publishers+' / 订阅 '+t.subscribers)
  const heartbeats=graph.heartbeat.map(t=>[
    t.topic+' · '+t.types.join(', '),
    '发布端 '+(t.sources.join('、')||'未发现'),
    '接收端 '+(t.sinks.join('、')||'未发现')
  ].join('\n'))
  return [
    'JointCommand',...(commands.length?commands:['未发现此类型话题']),
    '\n心跳候选话题 · 协议待核实',...(heartbeats.length?heartbeats:['未发现']),
    '\n底层与心跳相关服务',...graph.services.map(s=>s.service+' · '+s.types.join(', ')),
    '\n控制节点订阅',...Object.entries(graph.inputs).map(([node,subs])=>node+' ← '+(subs.join('、')||'无'))
  ].join('\n')
}

// Measure only the frames the operator actually received. This path never sends a POST.
export function createWheelCheck(event){
  const button=el('sampleWheel'),result=el('wheelResult')
  let test=null,axis=null
  function finish(text){
    test=null
    result.textContent=text
    button.textContent='检查轮毂反馈 · 5 秒'
    if (text) event(axis+' · '+text)
  }
  button.onclick=()=>{
    if (test) return finish('已取消采样。')
    test={start:performance.now(),count:0,peak:0,echo:null}
    button.textContent='取消采样'
    result.textContent='采集实机反馈中，不发送指令。'
  }
  return function refresh(s,stale,name,index){
    if (axis!==name){
      if (test) finish('切换轴或视图，已取消采样。')
      axis=name
      result.textContent='只读采样，不会驱动轮子。'
    }
    el('wheelCheck').hidden=!name?.endsWith('4_foot')
    button.disabled=stale
    if (!test) return
    const now=performance.now()
    if (stale||now-(test.last??test.start)>500) return finish('反馈中断，已取消采样。')
    if (test.stamp===s.stamp) return
    test.stamp=s.stamp
    test.last=now
    test.count++
    test.initial??=s.q[index]
    test.peak=Math.max(test.peak,Math.abs(s.v[index]))
    const echo=s.echoVelocity?.[index]
    if (Number.isFinite(echo)) test.echo=Math.max(test.echo??0,Math.abs(echo))
    if (now-test.start<5000) return
    const target=test.echo===null?'无同帧数据':test.echo.toFixed(4)+' rad/s'
    finish(test.count+' 帧 · 编码器变化 '+(s.q[index]-test.initial).toFixed(4)+' rad · 实测峰值 '+
      test.peak.toFixed(4)+' rad/s · 回显峰值 '+target)
  }
}

export function createDrive(config,post,event,metric){
  const amount=el('jogAmount'),duration=el('jogDuration')
  const profile=el('jogProfile'),choices={}
  let axis
  function showGains(){
    const gains=axis.profiles[profile.value]
    const wheel=axis.name.endsWith('4_foot')
    el('jogGains').replaceChildren()
    metric('jogGains','位置权重 Kp',gains.kp+' N·m/rad')
    metric('jogGains','速度权重 Kd',gains.kd+' N·m·s/rad')
    metric('jogGains','位置 / 速度目标',wheel?'q₀ / v(t)':'q₀ + Δq(t) / 0')
    metric('jogGains','前馈 N·m',wheel?compact(gains.ff_per_rad_s)+' × v(t)':'0')
  }
  profile.onchange=()=>{
    choices[axis.defaultProfile]=profile.value
    showGains()
  }
  let udp=false,lease=null
  const plus=el('jogPlus'),minus=el('jogMinus'),stop=el('jogStop')
  const dialog=el('jogDialog'),send=el('sendJog'),confirm=el('confirmJog')
  let name,unit,sim=true,ticket=null,draft=null,attempt=null,submitting=false,last=''
  let simPendingUntil=0
  function bounds(){
    const wheel=name.endsWith('4_foot')
    unit=wheel?'rad/s':'rad'
    if(udp){
      amount.removeAttribute('max')
      duration.removeAttribute('min')
      duration.removeAttribute('max')
    } else {
      duration.min=config.jogLimits.min_time
      duration.max=config.jogLimits.max_time
      amount.max=wheel?config.jogLimits.velocity:config.jogLimits.position
    }
    amount.value=udp?(wheel?'0.1':'0.005'):(wheel?'0.25':'0.01')
    el('jogUnit').textContent='峰值 · '+unit
    el('jogField').textContent=wheel?'轮速增量':'角度增量'
    if (dialog.open) dialog.close()
  }
  function select(selected){
    if (selected.name===name) return
    axis=selected
    name=selected.name
    profile.replaceChildren(...Object.keys(axis.profiles).map(key=>new Option(profileTitle(key),key)))
    profile.value=choices[axis.defaultProfile]||axis.defaultProfile
    showGains()
    bounds()
  }
  function valid(){
    return amount.validity.valid && amount.valueAsNumber>0 && duration.validity.valid && duration.valueAsNumber>0
  }
  function start(sign){
    if (plus.disabled||submitting||!valid()) return
    const body={name,delta:sign*amount.valueAsNumber,duration:duration.valueAsNumber}
    if(sim||udp) body.profile=profile.value
    if (sim) return dispatch('sim/jog',body)
    if (!ticket) return
    if(udp){
      if(lease) dispatch('udp/jog',{...body,ticket,lease})
      return
    }
    draft={...body,ticket,confirm:true}
    el('jogDetails').replaceChildren()
    metric('jogDetails','硬件轴',name)
    metric('jogDetails','峰值增量',body.delta+' '+unit)
    metric('jogDetails','时长',body.duration+' s')
    metric('jogDetails','输出话题',config.jointTopics[1])
    confirm.checked=false
    send.disabled=true
    dialog.showModal()
  }
  async function dispatch(path,body){
    if (submitting) return
    submitting=true
    try {
      const response=await post(path,body)
      if(response.queued===false){
        event(protection(response.detail)||'指令未发送')
        return
      }
      if (path==='sim/jog' && sim) {
        // A short simulated pulse can finish before the next rendered state.
        simPendingUntil=performance.now()+body.duration*1000
        stop.disabled=false
        plus.disabled=minus.disabled=true
      } else if (path==='sim/jog_stop') simPendingUntil=0
      const target=path.startsWith('sim/')?'仿真':path.startsWith('udp/')?'实机 UDP':'ROS 2'
      if(path==='udp/jog'){
        attempt=body.ticket
        ticket=null
        stop.disabled=false
        plus.disabled=minus.disabled=true
      }
      event(target+(path.endsWith('stop')?' · 已请求停止点动':' · 已提交点动 '+body.name+' '+body.delta+' '+unit))
    } catch {event('点动请求未确认，请核对目标、控制权和数据连接。')}
    finally {submitting=false}
  }
  plus.onclick=()=>start(1)
  minus.onclick=()=>start(-1)
  el('closeJog').onclick=()=>dialog.close()
  dialog.onclose=()=>{draft=null;confirm.checked=false;send.disabled=true}
  confirm.onchange=()=>{send.disabled=!confirm.checked||!ticket||ticket!==draft?.ticket}
  send.onclick=()=>{
    if (!dialog.open||sim||send.disabled||!draft||ticket!==draft.ticket||!confirm.checked) return
    const body=draft
    dialog.close()
    dispatch('live/jog',body)
  }
  stop.onclick=()=>{
    if (sim) return dispatch('sim/jog_stop',{})
    if (attempt) dispatch(udp?'udp/jog_stop':'live/jog_stop',{attempt})
  }
  function refresh(s,stale,simulation,pending,sessionLease){
    sim=simulation
    const useUdp=!sim&&Boolean(config.udpJog)
    el('jogPreview').hidden=el('jogDirect').hidden=!useUdp
    if(udp!==useUdp){
      plus.textContent=useUdp?'＋ 实机正向':'＋ 正向'
      minus.textContent=useUdp?'− 实机负向':'− 负向'
      udp=useUdp
      duration.value=udp?'0.2':'0.3'
      bounds()
    }
    lease=sessionLease
    const d=sim?null:udp?s.udp?.jog:stale?null:s.drive
    ticket=stale||(udp&&!lease)?null:d?.ticket
    if (dialog.open && (!ticket||draft?.ticket!==ticket)){
      dialog.close()
      event('点动条件变化，请重新核对。')
    }
    if (sim) attempt=null
    else if (d) attempt=d.active?d.attempt:null
    if (!sim||s.jogging||!s.owned||s.stopped) simPendingUntil=0
    const active=sim?s.jogging||performance.now()<simPendingUntil:Boolean(attempt)
    const ready=sim?s.owned&&!s.stopped&&s.active==null:ticket
    plus.disabled=minus.disabled=stale||!ready||!valid()||submitting||pending
    stop.disabled=!active||submitting
    amount.disabled=duration.disabled=profile.disabled=active||submitting
    el('jogCalibration').hidden=!udp&&!sim
    el('jogTitle').textContent=sim?s.loopback?'UDP 回环点动':'仿真点动':udp?'实机 UDP 点动':'单轴点动 · ROS 2'
    if(udp&&valid()){
      const peak=amount.valueAsNumber,limit=config.udpLimits[name],g=axis.profiles[profile.value]
      const angle=(limit.position?peak:peak*0.5*duration.valueAsNumber)*180/Math.PI
      const range=!limit.position?'连续旋转':limit.measured?
        '编码器软限位（实测） ['+limit.position.map(x=>x.toFixed(4)).join(', ')+'] rad':
        '编码器软限位（估算） ['+limit.position.map(compact).join(', ')+'] rad'
      el('jogPreview').textContent=(limit.position?'目标偏移 ±':'理想轮转角 ±')+compact(angle)+'° · 前馈峰值 '+
        compact(peak*g.ff_per_rad_s)+' N·m · '+range+' · 速度上限 '+compact(limit.speed)+' rad/s · 力矩上限 '+limit.effort+' N·m'
    } else el('jogPreview').textContent=''
    const hint=stale?'等待新鲜反馈。':sim?!s.owned?'请先选择仿真控制或 UDP 回环台架。':'以当前姿态为起点，只驱动所选轴。':
      udp?(!s.udp?.active?'先完成 UDP 握手。':!lease?'仅发起握手的页面可操作。':active?'正在发送实机指令。':
        d?.reason?protection(d.blockDetail):!ticket?'等待反馈。':'正负方向按原始编码器坐标。'):
      config.udpPeer?'实机会话仅查看反馈。运动帧测试请切至「单轴仿真」并连接 UDP 回环台架。':
      !config.jointTopics?(s.interfaces?.commands.length===0?'未发现 JointCommand 话题，实机输出关闭。':'未配置关节输出。'):
      d?.reason?(reasons[d.reason]||'关节接口异常')+'。':'原始硬件方向，发布成功不代表电机执行。'
    el('jogHint').textContent=hint+(udp?
      (valid()?'':' 峰值和时长均需为正数，方向由按钮选择。'):
      ' 上限 '+amount.max+' '+unit+'，'+duration.min+'–'+duration.max+' s。')
    el('jointGraph').hidden=sim
    if (!sim){
      const text=describeInterfaces(stale?null:s.interfaces)
      if (el('discovery').textContent!==text) el('discovery').textContent=text
    }
    const result=d&&phases[d.phase]?d.name+' · '+phases[d.phase]+(udp?
      ' · 本机发送 '+d.count+' 帧（零增益 '+d.releases+'） · 反馈峰值 '+d.peakSpeed.toFixed(4)+' rad/s · 位移峰值 '+
      d.peakTravel.toFixed(5)+' rad'+
      (d.passivePeak?' · 其他轴最大位移 '+d.passivePeak.axis+' '+d.passivePeak.travel.toFixed(5)+' rad':'')+
      (d.fault?' · '+(protection(d.detail)||udpReasons[d.fault]||d.fault):''):' · 已发布 '+d.count+' 帧'):''
    el('jogStatus').classList.toggle('bad',Boolean(udp&&d?.fault))
    el('jogStatus').textContent=result
    el('jogStatus').hidden=!result
    el('jogSent').hidden=!udp||!d?.peakTarget
    el('jogSent').textContent=udp&&d?.peakTarget?
      d.name+' · '+profileTitle(d.profile)+' · 已发峰值帧（不含零增益帧） · '+describeTarget(d.peakTarget):''
    if (result && !d.active && last!==d.attempt+d.phase){
      event(result)
      last=d.attempt+d.phase
    }
  }
  return {select,refresh}
}
