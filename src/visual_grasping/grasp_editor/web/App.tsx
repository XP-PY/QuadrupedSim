import React, { useEffect, useRef, useState } from 'react'
import { createRoot } from 'react-dom/client'
import {
  ArrowDown,
  ArrowUp,
  Box,
  Check,
  ChevronDown,
  CircleAlert,
  CircleCheck,
  Cuboid,
  Download,
  FolderInput,
  LoaderCircle,
  Move3D,
  PackageOpen,
  Plus,
  RefreshCw,
  RotateCcw,
  Save,
  SlidersHorizontal,
  Sparkles,
  X,
} from 'lucide-react'
import { Euler, MathUtils, Quaternion } from 'three'
import { Algorithm, Catalog, ObjectInfo, Proposal, Row, Vec, entry, nameOf, request } from './types'
import Viewport from './Viewport'
import './style.css'

function Brand() {
  return (
    <div className="brand">
      <svg width="34" height="34" viewBox="0 0 36 36" fill="none">
        <rect width="36" height="36" rx="9" fill="#2164ee" />
        <path d="m18 7 8 4.5-8 4.6-8-4.6zM9 14l7.8 4.4v9L9 23zm18 0-7.8 4.4v9L27 23z" fill="white" />
        <path
          d="M5 15V8l6-3m20 10V8l-6-3M12 28l6 3 6-3"
          stroke="#adceff"
          strokeWidth="1.5"
          strokeLinecap="round"
        />
      </svg>
      <b>Grasp Editor</b>
    </div>
  )
}

function Thumbnail({ name }: { name: string }) {
  if (name === 'cube')
    return (
      <svg viewBox="0 0 48 48">
        <path d="M24 5 43 15 24 25 5 15Z" fill="#fa7268" />
        <path d="M5 15 24 25V44L5 34Z" fill="#ef463d" />
        <path d="M43 15 24 25V44L43 34Z" fill="#c32c26" />
      </svg>
    )
  if (name === 'bottle' || name === 'mustard')
    return (
      <svg viewBox="0 0 48 48">
        <path
          d="M12 15Q12 8 24 8T36 15V37Q36 43 24 43T12 37Z"
          fill={name === 'bottle' ? '#347be2' : '#eaa212'}
        />
        <ellipse cx="24" cy="14" rx="12" ry="5" fill={name === 'bottle' ? '#75aafa' : '#f9bd39'} />
        <path d="M16 13V6H32V13Q24 19 16 13Z" fill="#f5b525" />
        <ellipse cx="24" cy="6" rx="8" ry="3" fill="#ffda61" />
        {name === 'mustard' && <path d="M13 22Q24 26 35 22V34Q24 39 13 34Z" fill="#fff1bd" />}
      </svg>
    )
  if (name === 'meat_can')
    return (
      <svg viewBox="0 0 48 48">
        <rect x="7" y="8" width="34" height="33" rx="6" fill="#336085" />
        <path d="M7 16h34v16H7z" fill="#ed9f5d" />
        <ellipse cx="24" cy="10" rx="17" ry="5" fill="#abbccc" />
        <path d="M14 23h20M18 27h12" stroke="white" strokeWidth="2" />
      </svg>
    )
  return <Cuboid />
}

const mm = (v: number) => +(v * 1000).toFixed(2)
const label = (id: number) => '#' + String(id).padStart(3, '0')
const format = (n: number) => (+n.toFixed(1)).toString()
function makeRow(p: Proposal, id: number): Row {
  return { ...p, id, original: p }
}

function Fields({ row, update, tool }: { row: Row; update: (r: Row) => void; tool: Catalog['tool'] }) {
  const position = row.position_m.map(mm)
  const angle = new Euler().setFromQuaternion(new Quaternion(...row.quaternion_xyzw), 'XYZ')
  const rotation = [angle.x, angle.y, angle.z].map(MathUtils.radToDeg)
  function field(k: string, value: number, onValue: (v: number) => void, min = -10000, max = 10000) {
    return (
      <label className="field" key={k}>
        <span>{k}</span>
        <input
          type="number"
          step="0.1"
          aria-label={k}
          min={min}
          max={max}
          defaultValue={format(value)}
          onKeyDown={(e) => {
            if (e.key === 'Enter') e.currentTarget.blur()
          }}
          onBlur={(e) => {
            const v = e.target.valueAsNumber
            if (!Number.isFinite(v) || v < min || v > max) {
              e.target.value = format(value)
              return
            }
            if (format(value) !== e.target.value) onValue(v)
          }}
        />
      </label>
    )
  }
  return (
    <div className="fields" key={JSON.stringify(entry(row))}>
      <div className="fieldlabel">
        TCP 位置 <small>mm</small>
      </div>
      <div className="inputs">
        {position.map((v, i) =>
          field('XYZ'[i], v, (n) => {
            const p: Vec = [...row.position_m]
            p[i] = n / 1000
            update({ ...row, position_m: p })
          }),
        )}
      </div>
      <div className="fieldlabel">
        旋转 · XYZ <small>°</small>
      </div>
      <div className="inputs">
        {rotation.map((v, i) =>
          field(
            'R' + 'xyz'[i],
            v,
            (n) => {
              const a = rotation.map(MathUtils.degToRad)
              a[i] = MathUtils.degToRad(n)
              const q = new Quaternion().setFromEuler(new Euler(a[0], a[1], a[2], 'XYZ'))
              update({ ...row, quaternion_xyzw: [q.x, q.y, q.z, q.w] })
            },
            -360,
            360,
          ),
        )}
      </div>
      <div className="fieldlabel">
        夹爪参数 <small>mm</small>
      </div>
      <div className="inputs">
        {field(
          '开口',
          mm(row.opening_m),
          (n) => update({ ...row, opening_m: n / 1000 }),
          mm(tool.min_gap_m),
          mm(tool.max_gap_m),
        )}
        {field('进近', mm(row.approach_m), (n) => update({ ...row, approach_m: n / 1000 }), 5, 300)}
      </div>
    </div>
  )
}

function App() {
  const [catalog, setCatalog] = useState<Catalog>()
  const [info, setInfo] = useState<ObjectInfo>()
  const [rows, setRows] = useState<Row[]>([])
  const [selected, setSelected] = useState<number[]>([])
  const [active, setActive] = useState(0)
  const [chosen, setChosen] = useState(false)
  const [algo, setAlgo] = useState<Algorithm>('graspgenx')
  const [count, setCount] = useState(100)
  const [busy, setBusy] = useState('')
  const [dirty, setDirty] = useState(false)
  const [error, setError] = useState('')
  const [notice, setNotice] = useState('')
  const [file, setFile] = useState<File>()
  const [units, setUnits] = useState('mm')
  const [newName, setNewName] = useState('')
  const [collapse, setCollapse] = useState(false)
  const list = useRef<HTMLDivElement>(null)
  const input = useRef<HTMLInputElement>(null)
  const pending = useRef(false)
  const focus = rows.find((r) => r.id === active)
  const selectedRows = selected.map((i) => rows.find((r) => r.id === i)!)
  const visible = chosen ? selectedRows : rows
  const locked = !!busy
  const ready = !!selected.length && !selectedRows.some((r) => r.blocked)
  const path = 'objects/' + info?.key
  useEffect(() => {
    if (!dirty) return
    const warn = (e: BeforeUnloadEvent) => {
      e.preventDefault()
      e.returnValue = ''
    }
    window.addEventListener('beforeunload', warn)
    return () => window.removeEventListener('beforeunload', warn)
  }, [dirty])
  useEffect(() => {
    if (!notice) return
    const id = setTimeout(() => setNotice(''), 3800)
    return () => clearTimeout(id)
  }, [notice])
  async function run(message: string, fn: () => Promise<void>) {
    if (pending.current) return
    pending.current = true
    setBusy(message)
    setError('')
    setNotice('')
    try {
      await fn()
    } catch (e) {
      setError((e as Error).message)
    } finally {
      pending.current = false
      setBusy('')
    }
  }
  const discard = () => !dirty || window.confirm('已选位姿尚未保存，确定放弃更改吗？')
  async function load(key: string) {
    const obj = await request<ObjectInfo>('objects/' + key)
    const saved = obj.grasps.map((g, i) => makeRow({ ...entry(g), blocked: g.blocked }, i + 1))
    setInfo(obj)
    setRows(saved)
    setSelected(saved.map((x) => x.id))
    setActive(saved[0]?.id ?? 0)
    setDirty(false)
    setChosen(!!saved.length)
    if (list.current) list.current.scrollTop = 0
    return obj
  }
  async function generate(key: string, keep: Row[], algorithm: Algorithm) {
    setBusy('正在生成候选并检查碰撞')
    const data = await request<Proposal[]>('objects/' + key + '/generate', 'POST', { algorithm, count })
    if (!data.length) throw new Error('没有可用候选，请检查模型尺寸或更换生成方法。')
    const first = 1 + Math.max(0, ...keep.map((r) => r.id))
    const keepKeys = new Set(keep.map((r) => JSON.stringify(entry(r))))
    const batch = data
      .filter((r) => !keepKeys.has(JSON.stringify(entry(r))))
      .map((r, i) => makeRow(r, first + i))
    setRows([...batch, ...keep])
    setActive(batch[0]?.id ?? keep[0]?.id ?? 0)
    setChosen(false)
    if (list.current) list.current.scrollTop = 0
    setNotice(`新增 ${batch.length} 个候选，${batch.filter((r) => !r.blocked).length} 个通过进近碰撞检查`)
  }
  useEffect(() => {
    void run('正在读取模型', async () => {
      const data = await request<Catalog>('catalog')
      setCatalog(data)
      const algorithm = data.graspgenx ? 'graspgenx' : 'axes'
      setAlgo(algorithm)
      const start = await load(data.objects[0])
      if (!start.revision) await generate(start.key, [], algorithm)
    })
  }, [])
  function toggle(row: Row) {
    setDirty(true)
    setActive(row.id)
    if (selected.includes(row.id)) {
      const rest = selected.filter((x) => x !== row.id)
      setSelected(rest)
      if (chosen) {
        setActive(rest[0] ?? row.id)
        if (!rest.length) setChosen(false)
      }
    } else setSelected([...selected, row.id])
  }
  function move(i: number, step: number) {
    const ids = [...selected]
    ids.splice(i + step, 0, ...ids.splice(i, 1))
    setSelected(ids)
    setDirty(true)
  }
  function edit(row: Row) {
    void run('正在检查夹爪进近', async () => {
      const check = await request<{ blocked: boolean }>(path + '/check', 'POST', entry(row))
      setRows((old) => old.map((r) => (r.id === row.id ? { ...row, ...check } : r)))
      if (selected.includes(row.id)) setDirty(true)
    })
  }
  function save() {
    void run('正在保存', async () => {
      const { revision } = await request<{ revision: string }>(path + '/library', 'PUT', {
        object_id: info!.key,
        gripper: catalog!.gripper,
        revision: info!.revision,
        grasps: selectedRows.map(entry),
      })
      setInfo({ ...info!, revision })
      setDirty(false)
      setNotice(`已保存 ${selected.length} 个抓法 · ${info!.key}.yaml`)
    })
  }
  function upload(e: React.FormEvent) {
    e.preventDefault()
    if (!file || !discard()) return
    void run('正在导入 CAD', async () => {
      const kind = file.name.split('.').pop()!.toLowerCase()
      const { key } = await request<{ key: string }>(
        `import?name=${encodeURIComponent(newName)}&kind=${kind}&units=${units}`,
        'POST',
        file,
      )
      setFile(undefined)
      setCatalog(await request<Catalog>('catalog'))
      await load(key)
      setNotice('已导入模型，请核对尺寸并生成候选。')
    })
  }
  const algorithmName = algo === 'axes' ? '几何轴向' : 'GraspGen-X'
  return (
    <div className="app">
      <header>
        <Brand />
        <span className="divider" />
        <strong>抓取位姿库</strong>
        <div className="grow" />
        <span className="savestate">{dirty ? '有未保存的更改' : info?.revision ? '已保存' : ''}</span>
        {info?.revision && !dirty && (
          <a className="btn" href={'/api/' + path + '/library.yaml'} download>
            <Download />
            导出 YAML
          </a>
        )}
        <button className="primary" disabled={!ready || locked} onClick={save}>
          <Save />
          保存位姿库{selected.length > 0 && ` (${selected.length})`}
        </button>
      </header>
      <div className="workspace">
        <aside className="left">
          <section className="objects">
            <h3>
              <Box />
              物体模型 <span className="badge">{catalog?.objects.length ?? 0}</span>
              <button
                className="icon"
                title="导入 CAD"
                disabled={locked || !catalog}
                onClick={() => input.current?.click()}
              >
                <Plus />
              </button>
            </h3>
            <input
              hidden
              ref={input}
              type="file"
              accept=".obj,.stl,.ply"
              onChange={(e) => {
                const f = e.target.files?.[0]
                e.target.value = ''
                if (f) {
                  setFile(f)
                  setNewName(
                    f.name
                      .replace(/\.[^.]*$/, '')
                      .replace(/[^\w-]/g, '_')
                      .slice(0, 64),
                  )
                  setError('')
                }
              }}
            />
            <div className="models">
              {catalog?.objects.map((key) => (
                <button
                  key={key}
                  disabled={locked}
                  className={key === info?.key ? 'model current' : 'model'}
                  onClick={() => {
                    if (info?.key !== key && discard())
                      void run('正在加载模型', () => load(key).then(() => {}))
                  }}
                >
                  <span className="thumb">
                    <Thumbnail name={key} />
                  </span>
                  <span className="modeltext">
                    <b>{nameOf(key)}</b>
                    <small>{key}</small>
                  </span>
                  {key === info?.key && <CircleCheck size={16} />}
                </button>
              ))}
            </div>
            <button className="import" disabled={locked || !catalog} onClick={() => input.current?.click()}>
              <FolderInput />
              导入 CAD 模型
            </button>
          </section>
          <section className="generate">
            <h3>
              <SlidersHorizontal />
              生成设置
            </h3>
            <label>抓取生成算法</label>
            <div className="select">
              <select
                aria-label="抓取生成算法"
                value={algo}
                disabled={locked}
                onChange={(e) => setAlgo(e.target.value as Algorithm)}
              >
                <option value="graspgenx">GraspGen-X</option>
                <option value="axes">几何轴向</option>
              </select>
              <ChevronDown />
            </div>
            {algo === 'graspgenx' && (
              <>
                <div className="numberline">
                  <label>采样数量</label>
                  <b>{count}</b>
                </div>
                <input
                  aria-label="采样数量"
                  type="range"
                  min={10}
                  max={200}
                  step={10}
                  value={count}
                  disabled={locked}
                  onChange={(e) => setCount(+e.target.value)}
                />
              </>
            )}
            {algo === 'axes' && <p>沿物体坐标轴生成最多 12 个正交抓法。</p>}
            <button
              className="primary generatebtn"
              disabled={!info || locked}
              onClick={() => void run('生成候选', () => generate(info!.key, selectedRows, algo))}
            >
              <Sparkles />
              生成候选
            </button>
            <span className="help">重新生成时保留已选位姿</span>
          </section>
          <div className="grow" />
          <div className="connection">
            <i className={catalog?.graspgenx ? 'online' : ''} />
            GraspGen-X {catalog?.graspgenx ? '已连接' : '未连接'}
            <button
              title="刷新服务状态"
              disabled={locked}
              onClick={() => void run('刷新服务', async () => setCatalog(await request<Catalog>('catalog')))}
            >
              <RefreshCw />
            </button>
          </div>
        </aside>
        <div className="center">
          <div className="objecthead">
            <div>
              <strong>{info ? nameOf(info.key) : '加载中'}</strong>
              <span className="objectid">{info?.key}</span>
            </div>
            <span className="extent">{info?.extents.map((x) => format(mm(x))).join(' × ')} mm</span>
          </div>
          {info && catalog && (
            <Viewport
              key={catalog.gripper}
              info={info}
              tool={catalog.tool}
              focus={focus}
              rows={rows}
              selected={selected}
            />
          )}
          <div className="statusbar">
            <span>
              <i className="blue" />
              当前位姿
            </span>
            <span>
              <i className="green" />
              已选
            </span>
            <span>
              <i className="red" />
              进近碰撞
            </span>
            <div className="grow" />
            <span title={catalog?.tool.model_url ? 'CTAG2F120D · Gemini 305' : undefined}>
              {catalog?.tool.model_url ? 'CTAG2F120D' : '平行夹爪'} · {catalog && mm(catalog.tool.max_gap_m)} mm
            </span>
          </div>
          {busy && (
            <div className="toast">
              <LoaderCircle className="spin" />
              {busy}
            </div>
          )}
          {!busy && notice && (
            <div className="toast success">
              <Check />
              {notice}
            </div>
          )}
        </div>
        <aside className="right">
          <nav>
            <button className={!chosen ? 'current' : ''} onClick={() => setChosen(false)}>
              候选位姿 <b>{rows.length}</b>
            </button>
            <button
              className={chosen ? 'current' : ''}
              onClick={() => {
                setChosen(true)
                if (!selected.includes(active)) setActive(selected[0] ?? 0)
              }}
            >
              已选 <b>{selected.length}</b>
            </button>
          </nav>
          <div className="colheads">
            <span>{chosen ? '优先级' : '编号'}</span>
            <span>{chosen ? '抓法' : '生成评分'}</span>
            <span>{chosen ? '排序' : '进近'}</span>
          </div>
          <div className="list" ref={list}>
            {!visible.length && (
              <div className="empty">
                <PackageOpen />
                <b>{chosen ? '还没有已选位姿' : '暂无候选位姿'}</b>
                <p>
                  {chosen
                    ? '勾选候选位姿后，在这里调整优先级。'
                    : `使用${algorithmName} 生成候选后，点击查看抓法。`}
                </p>
              </div>
            )}
            {visible.map((r, i) => (
              <div key={r.id} className={'row' + (active === r.id ? ' active' : '')}>
                <input
                  type="checkbox"
                  aria-label={'选择 ' + label(r.id)}
                  checked={selected.includes(r.id)}
                  disabled={locked || (r.blocked && !selected.includes(r.id))}
                  onChange={() => toggle(r)}
                />
                <button onClick={() => setActive(r.id)} className="rowmain">
                  <b>{chosen ? i + 1 : label(r.id)}</b>
                  {chosen ? (
                    <span>
                      {label(r.id)} · {r.source === 'axes' ? '几何' : 'GX'}
                    </span>
                  ) : r.source === 'axes' ? (
                    <small>几何轴向</small>
                  ) : (
                    <span className="score">
                      <span>
                        <i style={{ width: Math.max(0, Math.min(100, r.score * 100)) + '%' }} />
                      </span>
                      {r.score.toFixed(3)}
                    </span>
                  )}
                  {!chosen && (
                    <span
                      title={r.blocked ? '进近路径穿过模型' : '进近检查通过'}
                      className={r.blocked ? 'bad' : 'ok'}
                    >
                      {r.blocked ? <CircleAlert /> : <CircleCheck />}
                    </span>
                  )}
                </button>
                {chosen && (
                  <div className="order">
                    {r.blocked && <CircleAlert className="bad" />}
                    <button disabled={i === 0 || locked} title="提高优先级" onClick={() => move(i, -1)}>
                      <ArrowUp />
                    </button>
                    <button
                      disabled={i === visible.length - 1 || locked}
                      title="降低优先级"
                      onClick={() => move(i, 1)}
                    >
                      <ArrowDown />
                    </button>
                  </div>
                )}
              </div>
            ))}
          </div>
          {focus && catalog && (
            <section className="details">
              <h3>
                <button className="collapse" onClick={() => setCollapse(!collapse)}>
                  <Move3D />
                  位姿参数 <b>{label(active)}</b>
                  <ChevronDown style={{ transform: collapse ? 'rotate(180deg)' : '' }} />
                </button>
                <button
                  className="icon"
                  title="还原参数"
                  disabled={locked}
                  onClick={() => edit(makeRow(focus.original, active))}
                >
                  <RotateCcw />
                </button>
              </h3>
              {!collapse && (
                <fieldset disabled={locked}>
                  <Fields row={focus} tool={catalog.tool} update={edit} />
                </fieldset>
              )}
              {focus.blocked && <div className="errlabel">夹爪进近时与物体相交，请调整位姿。</div>}
              <button
                disabled={locked || (focus.blocked && !selected.includes(active))}
                onClick={() => toggle(focus)}
                className="selectone"
              >
                {selected.includes(active) ? (
                  <>
                    <Check />
                    已选中 · 点击移除
                  </>
                ) : (
                  <>
                    <Plus />
                    加入已选
                  </>
                )}
              </button>
            </section>
          )}
        </aside>
      </div>
      {file && (
        <div className="overlay">
          <form onSubmit={upload}>
            <h3>
              <FolderInput />
              导入 CAD 模型
              <button type="button" className="icon" onClick={() => setFile(undefined)}>
                <X />
              </button>
            </h3>
            <p>
              {file.name} · {(file.size / 1048576).toFixed(2)} MB
            </p>
            <label>模型标识</label>
            <input
              required
              pattern="[A-Za-z0-9_\-]{1,64}"
              value={newName}
              onChange={(e) => setNewName(e.target.value)}
            />
            <label>原始长度单位</label>
            <select value={units} onChange={(e) => setUnits(e.target.value)}>
              <option value="mm">毫米</option>
              <option value="cm">厘米</option>
              <option value="m">米</option>
            </select>
            <p>
              保留 CAD 原点与方向，统一转换为米。支持单文件 STL、OBJ、PLY，最大 16 MiB，25
              万个三角面。导入后使用独立的几何模型。
            </p>
            <button className="primary" disabled={locked}>
              导入模型
            </button>
          </form>
        </div>
      )}
      {error && (
        <div className="error">
          <CircleAlert />
          {error}
          <button title="关闭" onClick={() => setError('')}>
            <X />
          </button>
        </div>
      )}
    </div>
  )
}
createRoot(document.getElementById('root')!).render(<App />)
