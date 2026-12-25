import {draw,phases,outcome} from './capture.js'

const $ = id => document.getElementById(id)
const reasons = {missing:'等待中央 IMU',invalid:'观测或输出无效',skew:'IMU 未对齐',ok:'推理中'}

export function createPreview({preview,axes,policyTrial},title,select,format){
  const {checkpoint,steps,hz,legScale,wheelScale,motion,wheelMode,gains} = preview
  $('preview').hidden=false
  $('checkpoint').textContent=checkpoint
  $('policyUnits').textContent='动作范围 −1 到 1。腿关节用 rad，相对当前角度偏移最多 '+legScale+
    ' rad，再按模型限位裁剪。轮毂用 rad/s，目标轮速为动作 × '+wheelScale+'。'
  $('policyInfo').textContent=steps.toLocaleString()+' 步 · '+hz+' Hz · 训练增益 '+motion+' / '+wheelMode+
    (policyTrial?' · 表格和绿色轮廓为未缩放的策略目标。实际发送值见试验栏与采集记录。':' · 上一步动作取自预览，未在实机执行。')
  const rows=axes.map(({name},i)=>{
    const row=$('policyRows').insertRow()
    const button=document.createElement('button')
    button.textContent=title(i)
    button.title=name
    button.onclick=()=>select(i)
    row.insertCell().append(button)
    const cells=Array.from({length:4},()=>row.insertCell())
    row.insertCell().textContent=gains[i].kp
    row.insertCell().textContent=gains[i].kd
    return {row,button,cells}
  })
  return (state,i)=>{
    const p=state?.prediction
    $('predictionState').textContent=reasons[p?.status]??(state?.stale?'等待反馈':'等待同步')
    $('predictionState').className='dot '+(p?.status==='ok'?'ok':'caution')
    $('policyTime').textContent=p?.inferenceMs!=null?format(p.inferenceMs,2)+' ms':'—'
    $('policySkew').textContent=p?.skewMs!=null?format(p.skewMs,2)+' ms':'—'
    const unit=i%4===3?'rad/s':'rad'
    $('traceTitle').textContent=title(i)+' / '+unit
    const actual=state?.measured?.[i],target=p?.targets?.[i]
    $('angle').textContent=format(actual)
    $('speed').textContent=format(target)
    $('torque').textContent=format(target-actual)
    rows.forEach(({row,button,cells},j)=>{
      row.classList.toggle('selected',i===j)
      button.setAttribute('aria-pressed',i===j)
      const value=state?.measured?.[j],goal=p?.targets?.[j],action=p?.action?.[j]
      cells[0].textContent=format(value,3)
      cells[1].textContent=format(action,3)
      cells[2].textContent=format(goal,3)
      cells[3].textContent=format(goal-value,3)
    })
  }
}

function policyHistory(axes,title,post){
  const history=$('recordHistory'),trials=$('recordTrials'),axis=$('recordAxis')
  const summary=$('recordSummary'),plot=$('recordPlot'),canvas=$('recordChart')
  const read=body=>post('policy/capture/review',body)
  axis.replaceChildren(...axes.map(({name},i)=>new Option(title(i),name)))
  axis.value='fl4_foot'
  let version=0,data=null,latest
  new ResizeObserver(()=>{if(data&&!plot.hidden) draw(canvas,data)}).observe(canvas)
  async function load(refresh,preferred){
    const id=++version
    plot.hidden=true
    summary.textContent='正在读取策略记录…'
    summary.className=''
    try {
      if(refresh){
        const {names}=await read({})
        if(id!==version) return
        const previous=preferred||trials.value
        trials.replaceChildren(...names.map(n=>new Option(n+'.sqlite3',n)))
        if(names.includes(previous)) trials.value=previous
      }
      if(!trials.value){summary.textContent='暂无策略采集记录。';return}
      const result=await read({name:trials.value,axis:axis.value})
      if(id!==version) return
      data=result
      const t=data.trial
      const custom=data.events?.filter(e=>e.mode==='custom'&&e.phase==='armed').at(-1)
      const settings=custom&&JSON.parse(custom.detail)
      summary.className=['incomplete','overflow'].includes(t.outcome)?'bad':''
      summary.textContent=[new Date(t.started_utc).toLocaleString('zh-CN',{hour12:false}),t.note,
        t.checkpoint,outcome[t.outcome]||t.outcome,t.duration_ns!=null?(t.duration_ns/1e9).toFixed(2)+' s':'',
        t.duration_ns!=null?'有效推理 '+t.predictions+' / '+t.frames+' 帧 · '+t.prediction_hz.toFixed(1)+' Hz':'',
        data.sent?.length?'已发 '+data.sentCount+' 帧':'未记录发送帧',
        settings?'最近自定义参数 '+Number((settings.scale*100).toPrecision(6))+'% / '+
          settings.seconds+' s / ±'+settings.span+' rad'+(settings.frames?'（计划 '+settings.frames+' 帧）':''):'',
        data.events?.length?'最近事件 '+data.events.at(-1).phase:'',
        data.states.length?'':'没有可绘制的样本'].filter(Boolean).join(' · ')
      $('recordSent').hidden=!data.sent?.length
      $('recordUnit').textContent=axis.value.endsWith('4_foot')?'轮速 · rad/s':'关节角 · rad'
      plot.hidden=!data.states.length
      if(!plot.hidden) draw(canvas,data)
    } catch {if(id===version) summary.textContent='无法读取策略记录，请检查采集文件。'}
  }
  history.ontoggle=()=>{if(history.open) load(true,latest)}
  $('recordRefresh').onclick=()=>load(true)
  trials.onchange=()=>{latest=trials.value;load(false)}
  axis.onchange=()=>load(false)
  return name=>{
    latest=name
    if(history.open) load(true,name)
  }
}

export function createPolicyCapture(config,title,post,event){
  const saved=policyHistory(config.axes,title,post)
  if(!config.preview){
    $('events').after($('recordHistory'))
    return
  }
  const start=$('recordStart'),stop=$('recordStop'),note=$('recordNote')
  const phase=$('recordPhase'),error=$('recordError'),stats=$('recordStats')
  let busy=false,trial,last=''
  async function submit(begin){
    if(busy) return
    busy=start.disabled=stop.disabled=true
    error.textContent=''
    try {
      await post('policy/capture/'+(begin?'start':'stop'),begin?{note:note.value}:{name:trial})
    } catch {error.textContent='采集请求未确认，请检查当前记录和面板连接。'}
    finally {busy=false}
  }
  start.onclick=()=>submit(true)
  stop.onclick=()=>submit(false)
  return (s,preview,offline)=>{
    const c=s.policyCapture,active=['starting','recording'].includes(c?.phase)
    const locked=active||c?.phase==='saving'
    $('policyCapture').hidden=!preview&&!locked
    if(locked&&trial!==c.name) note.value=c.note
    trial=c?.name
    start.disabled=busy||locked||offline||Boolean(s.udp?.active)||!preview||s.stale||!s.q
    stop.disabled=busy||!active||offline||Boolean(s.udp?.active)
    note.disabled=busy||locked
    phase.textContent=offline?'连接中断':phases[c?.phase]||'未采集'
    phase.className='dot '+(offline||c?.error?'bad':active?'ok':'')
    stats.textContent=c?[c.seconds.toFixed(1)+' s','有效推理 '+c.predictions+' / '+c.frames+' 帧',
      c.hz.toFixed(1)+' Hz','最大间隔 '+c.gapMs+' ms',c.name+'.sqlite3',
      config.policyTrial?'已发 '+c.sent+' 帧':'',
      active?(config.policyTrial?'断开后请手动停止采集':'切换页面后继续采集'):outcome[c.outcome]].filter(Boolean).join(' · '):
      '记录 16 轴反馈、中央 IMU、观测与策略输出。仅保存到面板所在电脑。'
    const key=trial+'/'+c?.phase
    if(offline||!c||key===last) return
    last=key
    if(c.phase==='saved'){
      event('已保存策略记录 · '+c.name+'.sqlite3')
      saved(c.name)
    } else if(c.phase==='error'){
      error.textContent=c.error==='overflow'?'采集写入队列已满，记录不完整。':'保存失败，请检查磁盘空间和目录权限。'
      event(error.textContent)
    } else if(c.phase==='recording'){
      error.textContent=''
      event('开始采集策略数据 · '+c.name)
    }
  }
}
