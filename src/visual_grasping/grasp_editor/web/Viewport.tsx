import { useEffect, useRef, useState } from 'react'
import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import {
  Axis3D,
  Box,
  Crosshair,
  Maximize,
  Minus,
  Play,
  Plus,
  Scan,
  SquareDashed,
  StopCircle,
} from 'lucide-react'
import { ObjectInfo, Row, Tool, Vec, ViewMode } from './types'

const vector = (v: Vec) => new T.Vector3(...v)
const axis = new T.Vector3(0, 0, 1)

function dispose(root: T.Object3D) {
  root.traverse((o) => {
    if (o instanceof T.Mesh || o instanceof T.Line || o instanceof T.Points) {
      o.geometry.dispose()
      for (const m of [o.material].flat()) {
        m.map?.dispose()
        m.dispose()
      }
    }
  })
}

function block(size: T.Vector3, center: T.Vector3, color: number, outline: boolean) {
  const geo = new T.BoxGeometry(size.x, size.y, size.z)
  const box = new T.Mesh(geo, new T.MeshStandardMaterial({ color, roughness: 0.6, metalness: 0.22 }))
  box.position.copy(center)
  const edges = new T.LineSegments(
    new T.EdgesGeometry(geo),
    new T.LineBasicMaterial({
      color: outline ? color : 0x233955,
      opacity: outline ? 0.65 : 0.42,
      transparent: true,
    }),
  )
  if (outline) {
    edges.position.copy(center)
    box.material.dispose()
    geo.dispose()
    return edges
  }
  box.add(edges)
  return box
}

function poseAssembly(model: T.Group, tool: Tool, gap: number, tone: number) {
  // The GLB contains the MJCF hierarchy with each mesh in its own link frame.
  const r = tool.link_radius_m!
  const theta = tool.open_angle_rad!
  const q = theta - Math.asin(Math.sin(theta) - (tool.max_gap_m - gap) / (2 * r))
  model.traverse((link) => {
    const { axis, polycoef } = link.userData
    if (axis && polycoef) {
      const angle = polycoef.reduceRight((v: number, c: number) => v * q + c, 0)
      link.quaternion.setFromAxisAngle(vector(axis), angle)
    }
    if (link instanceof T.Mesh && link.name.endsWith('_pad')) {
      link.material.color.setHex(tone)
    }
  })
}

function gripper(tool: Tool, row: Row, ghost: boolean, selected: boolean, model?: T.Group) {
  const group = new T.Group()
  const tcp = vector(tool.mount_tcp_m)
  const tone = row.blocked ? 0xe24d31 : selected ? 0x069379 : 0x3571d6
  group.position.copy(vector(row.position_m))
  group.quaternion.fromArray(row.quaternion_xyzw)
  if (model) {
    poseAssembly(model, tool, row.opening_m, tone)
    group.add(model)
    return group
  }
  group.add(
    block(vector(tool.palm_size_m), vector(tool.palm_center_m).sub(tcp), ghost ? tone : 0x445673, ghost),
  )
  for (const sign of [-1, 1]) {
    const center = vector(tool.finger_sweep_center_m).sub(tcp)
    center.x += (sign * (row.opening_m + tool.finger_width_m)) / 2
    const size = new T.Vector3(tool.finger_width_m, tool.finger_span_m, tool.finger_depth_m)
    if (tool.link_radius_m && tool.open_angle_rad !== undefined) {
      // Match the arc of the parallel pads in the simulation. The diagonal
      // is a visual guide between the palm and the jaw, not a contact box.
      const r = tool.link_radius_m
      const sine = Math.sin(tool.open_angle_rad) - (tool.max_gap_m - row.opening_m) / (2 * r)
      center.z -= r * (1 - Math.sqrt(Math.max(0, 1 - sine * sine)))
      const start = vector(tool.palm_center_m).sub(tcp)
      start.z += tool.palm_size_m[2] / 2
      start.x += sign * tool.palm_size_m[0] / 4
      const end = center.clone()
      end.z -= size.z / 2
      const length = start.distanceTo(end)
      const link = block(new T.Vector3(size.x, size.y / 2, length), start.clone().lerp(end, 0.5),
                         ghost ? tone : 0x607798, ghost)
      link.quaternion.setFromUnitVectors(axis, end.sub(start).normalize())
      group.add(link)
    }
    if (ghost) group.add(block(size, center, tone, true))
    if (!ghost) {
      const shaft = center.clone()
      shaft.z -= 0.0115
      group.add(block(new T.Vector3(size.x, size.y, size.z - 0.023), shaft, 0x607798, false))
      const zone = center.clone()
      zone.z += (size.z - 0.023) / 2
      group.add(block(new T.Vector3(size.x, size.y, 0.023), zone, tone, false))
    }
  }
  return group
}

function compass(canvas: HTMLCanvasElement, camera: T.Camera) {
  const c = canvas.getContext('2d')!
  c.clearRect(0, 0, 176, 176)
  const rot = camera.quaternion.clone().invert()
  const labels = ['X', 'Y', 'Z']
  const colors = ['#df5754', '#159678', '#3375e2']
  const points = labels
    .map((label, i) => ({
      label,
      color: colors[i],
      p: new T.Vector3().setComponent(i, 1).applyQuaternion(rot),
    }))
    .sort((a, b) => a.p.z - b.p.z)
  for (const { p, label, color } of points) {
    const x = p.x * 59,
      y = -p.y * 59
    c.lineWidth = 3
    c.strokeStyle = color
    c.beginPath()
    c.moveTo(88, 88)
    c.lineTo(88 + x, 88 + y)
    c.stroke()
    c.fillStyle = color
    c.beginPath()
    c.arc(88 + x, 88 + y, 16, 0, Math.PI * 2)
    c.fill()
    c.fillStyle = '#fff'
    c.font = 'bold 19px Arial'
    c.textAlign = 'center'
    c.textBaseline = 'middle'
    c.fillText(label, 88 + x, 89 + y)
  }
}

function createViewport(
  el: HTMLDivElement,
  mini: HTMLCanvasElement,
  info: ObjectInfo,
  articulated: boolean,
  fail: (s: string) => void,
) {
  const renderer = new T.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: false })
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
  renderer.domElement.setAttribute('aria-label', '物体与夹爪三维视图')
  el.appendChild(renderer.domElement)
  const scene = new T.Scene()
  const camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.0001, 100)
  camera.up.set(0, 0, 1)
  const orbit = new OrbitControls(camera, renderer.domElement)
  orbit.enableDamping = false
  orbit.minZoom = 0.16
  orbit.maxZoom = 16
  const light = new T.DirectionalLight(0xfffaf4, 2.15)
  light.position.set(2, -4, 6)
  const fill = new T.DirectionalLight(0xd1e4ff, 1.35)
  fill.position.set(-4, 1, 2)
  scene.add(light, fill, new T.HemisphereLight(0xffffff, 0xd6e2ef, 1.68))
  const extent = Math.max(...info.extents)
  const origin = new T.Vector3()
  const offset = new T.Vector3()
  let active = true,
    span = extent * 2.7
  const gridStep = extent > 0.25 ? 0.05 : 0.01
  const grid = new T.GridHelper(gridStep * 120, 120, 0x9aaac2, 0xc3cfdf)
  grid.rotation.x = Math.PI / 2
  grid.material.depthWrite = false
  grid.renderOrder = -2
  grid.material.color.setRGB(1.31, 1.22, 1.13)
  grid.position.z = -info.extents[2] / 2 - 0.0002
  scene.add(grid)
  const triad = new T.AxesHelper(Math.max(0.05, extent * 0.85))
  for (const mat of [triad.material].flat()) {
    mat.depthTest = false
    mat.transparent = true
  }
  triad.renderOrder = 30
  triad.visible = false
  scene.add(triad)
  const helpers = new T.Group()
  scene.add(helpers)
  let current: T.Group | null = null
  let activeModel: T.Group | undefined
  let contact = new T.Vector3(),
    travel = new T.Vector3()
  const draw = () => {
    if (!active) return
    renderer.render(scene, camera)
    compass(mini, camera)
  }
  const resize = () => {
    const w = el.clientWidth || 1,
      h = el.clientHeight || 1
    const s = span / (2 * Math.min(w, h))
    camera.left = -w * s
    camera.right = w * s
    camera.top = h * s
    camera.bottom = -h * s
    renderer.setSize(w, h)
    camera.updateProjectionMatrix()
    draw()
  }
  const home = (view = 'iso') => {
    const dir =
      view === 'top'
        ? new T.Vector3(0, -0.00001, 1)
        : view === 'front'
          ? new T.Vector3(0, -1, 0)
          : articulated
            ? new T.Vector3(1.45, -0.7, 1.55)
            : new T.Vector3(1.05, -1.75, 1.15)
    orbit.target.copy(origin).add(offset)
    camera.position.copy(orbit.target).add(dir.normalize().multiplyScalar(Math.max(1, extent * 2)))
    camera.zoom = 1
    camera.updateProjectionMatrix()
    orbit.update()
    draw()
  }
  home()
  const sizing = new ResizeObserver(resize)
  sizing.observe(el)
  orbit.addEventListener('change', draw)
  new GLTFLoader().load(
    `/api/objects/${info.key}/model.glb`,
    (gltf) => {
      if (!active) {
        dispose(gltf.scene)
        return
      }
      const bounds = new T.Box3().setFromObject(gltf.scene)
      const old = origin.clone()
      bounds.getCenter(origin)
      camera.position.add(origin.clone().sub(old))
      orbit.target.copy(origin).add(offset)
      grid.position.copy(origin)
      grid.position.z = bounds.min.z - 0.0002
      gltf.scene.traverse((o) => {
        if (o instanceof T.Mesh && o.material instanceof T.MeshStandardMaterial) {
          o.material.metalness = 0.02
          o.material.roughness = 0.68
          o.material.side = T.DoubleSide
        }
      })
      scene.add(gltf.scene)
      orbit.update()
      draw()
    },
    undefined,
    () => {
      if (active) fail('无法加载 CAD 几何，请检查模型文件。')
    },
  )
  return {
    home,
    zoom(factor: number) {
      camera.zoom = T.MathUtils.clamp(camera.zoom * factor, 0.16, 16)
      camera.updateProjectionMatrix()
      draw()
    },
    visible(axes: boolean, floor: boolean) {
      triad.visible = axes
      grid.visible = floor
      draw()
    },
    update(tool: Tool, focus: Row | undefined, ghosts: Row[], selected: number[], model?: T.Group) {
      // The active CAD is shared across edits. Dispose only temporary helpers.
      activeModel?.removeFromParent()
      activeModel = model
      dispose(helpers)
      helpers.clear()
      const previous = current
      current = null
      if (focus) {
        current = gripper(tool, focus, false, selected.includes(focus.id), model)
        current.userData.id = focus.id
        contact = current.position.clone()
        travel = axis.clone().applyQuaternion(current.quaternion).multiplyScalar(-focus.approach_m)
        const mat = new T.LineDashedMaterial({
          color: 0x2882f0,
          dashSize: 0.003,
          gapSize: 0.002,
          depthTest: false,
          transparent: true,
          opacity: 0.83,
        })
        const path = new T.Line(
          new T.BufferGeometry().setFromPoints([contact, contact.clone().add(travel)]),
          mat,
        )
        path.computeLineDistances()
        path.renderOrder = 5
        const dot = new T.Mesh(
          new T.SphereGeometry(0.0023),
          new T.MeshBasicMaterial({ color: 0x1469ec, depthTest: false, transparent: true }),
        )
        dot.position.copy(contact)
        dot.renderOrder = 6
        helpers.add(current, path, dot)
      }
      for (const row of ghosts) {
        if (row.id !== focus?.id) helpers.add(gripper(tool, row, true, selected.includes(row.id)))
      }
      const shift = new T.Vector3()
      let next = current || ghosts.length ? Math.max(ghosts.length ? 0.355 : 0.252, extent * 2.5) : extent * 2.7
      if (articulated && (current || ghosts.length)) {
        // Frame the entire approach, including the offset camera, without
        // moving the view during playback. Other candidates stay wireframes.
        const reach = tool.mount_tcp_m[2] + (current ? travel.length() : 0)
        if (!ghosts.length) {
          shift.copy(travel).normalize().multiplyScalar(reach / 2)
          next = Math.max(extent * 2.5, (reach + extent + 0.02) * 1.22)
        } else {
          next = Math.max(extent * 2.5, (reach + extent) * 2.15)
        }
      } else if (current && ghosts.length === 0) {
        shift.copy(travel).normalize().multiplyScalar(0.042)
      }
      orbit.target.sub(offset).add(shift)
      camera.position.sub(offset).add(shift)
      offset.copy(shift)
      if (!!previous !== !!current) camera.zoom = 1
      if (span !== next) {
        span = next
        resize()
      }
      draw()
    },
    progress(t: number) {
      if (current) current.position.copy(contact).addScaledVector(travel, 1 - t)
      if (current && !articulated) {
        const base = Math.max(helpers.children.length > 3 ? 0.355 : 0.252, extent * 2.5)
        const targetSpan = base + travel.length() * (1 - t) * 2.1
        if (targetSpan !== span) {
          span = targetSpan
          resize()
          return
        }
      }
      draw()
    },
    destroy() {
      active = false
      activeModel?.removeFromParent()
      sizing.disconnect()
      orbit.dispose()
      dispose(scene)
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    },
  }
}

type Props = { info: ObjectInfo; tool: Tool; focus?: Row; rows: Row[]; selected: number[] }
export default function Viewport({ info, tool, focus, rows, selected }: Props) {
  const mount = useRef<HTMLDivElement>(null)
  const mini = useRef<HTMLCanvasElement>(null)
  const world = useRef<ReturnType<typeof createViewport>>()
  const [mode, setMode] = useState<ViewMode>('one')
  const [axes, setAxes] = useState(false),
    [floor, setFloor] = useState(true)
  const [error, setError] = useState('')
  const [model, setModel] = useState<T.Group>()
  const [showCad, setShowCad] = useState(true)
  const [fraction, setFraction] = useState(1),
    [play, setPlay] = useState(false)
  useEffect(() => {
    setMode('one')
    setError('')
    try {
      world.current = createViewport(mount.current!, mini.current!, info, !!tool.model_url, setError)
    } catch {
      setError('无法创建三维视图，请在浏览器中启用 WebGL 2。')
    }
    return () => world.current?.destroy()
  }, [info.key, tool.model_url])
  useEffect(() => world.current?.visible(axes, floor), [axes, floor, info.key])
  useEffect(() => {
    if (!tool.model_url) return
    let active = true
    let loaded: T.Group | undefined
    new GLTFLoader().load(tool.model_url, ({ scene }) => {
      if (!active) return dispose(scene)
      scene.traverse((o) => {
        if (!(o instanceof T.Mesh)) return
        const [r, g, b] = o.userData.rgba ?? [0.55, 0.58, 0.62]
        o.material.dispose()
        o.material = new T.MeshStandardMaterial({
          color: new T.Color().setRGB(r, g, b, T.SRGBColorSpace),
          metalness: 0.18, roughness: 0.55, side: T.DoubleSide,
        })
      })
      loaded = scene
      setModel(scene)
    }, undefined, () => {
      if (active) setError('无法加载夹爪 CAD，已显示简化模型。请检查场景网格。')
    })
    return () => {
      active = false
      if (loaded) dispose(loaded)
    }
  }, [tool.model_url])
  useEffect(() => {
    const highlighted = mode !== 'selected' || selected.includes(focus?.id ?? -1) ? focus : undefined
    world.current?.update(
      tool,
      highlighted,
      mode === 'one' ? [] : mode === 'selected' ? rows.filter((r) => selected.includes(r.id)) : rows,
      selected,
      showCad ? model : undefined,
    )
    world.current?.progress(fraction)
  }, [focus, rows, selected, mode, tool, model, showCad, info.key])
  useEffect(() => {
    setPlay(false)
    setFraction(1)
  }, [focus?.id, info.key])
  useEffect(() => {
    world.current?.progress(fraction)
  }, [fraction])
  useEffect(() => {
    if (!play) return
    const start = performance.now()
    let frame: number
    const tick = (t: number) => {
      const next = Math.min(1, Math.max(0, (t - start) / 1700))
      setFraction(next)
      if (next < 1) frame = requestAnimationFrame(tick)
      else setPlay(false)
    }
    frame = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(frame)
  }, [play])
  return (
    <main className="scene">
      <div className="canvas" ref={mount} />
      <div className="viewhead">
        <div className="segments">
          {(['one', 'selected', 'all'] as const).map((v, i) => (
            <button key={v} className={mode === v ? 'active' : ''} onClick={() => setMode(v)}>
              {['当前', '已选', '全部'][i]}
            </button>
          ))}
        </div>
        <div className="viewbuttons">
          {tool.model_url && (
            <button
              className={showCad && model ? 'on' : ''}
              title="显示夹爪 CAD 与 Gemini 305 相机"
              aria-pressed={showCad && !!model}
              disabled={!model}
              onClick={() => setShowCad(!showCad)}
            >
              {model ? 'CAD' : '加载中'}
            </button>
          )}
          <button className={axes ? 'on' : ''} onClick={() => setAxes(!axes)} title="物体坐标轴">
            <Axis3D />
          </button>
          <button className={floor ? 'on' : ''} onClick={() => setFloor(!floor)} title="参考网格">
            <SquareDashed />
          </button>
          <button title="俯视" onClick={() => world.current?.home('top')}>
            <Scan />
          </button>
          <button title="正视" onClick={() => world.current?.home('front')}>
            <Box />
          </button>
          <button title="重置视角" onClick={() => world.current?.home()}>
            <Maximize />
          </button>
        </div>
      </div>
      {error && <div className="viewerror">{error}</div>}
      <canvas className="compass" width={176} height={176} ref={mini} />
      <div className="zoom viewbuttons">
        <button title="放大" onClick={() => world.current?.zoom(1.2)}>
          <Plus />
        </button>
        <button title="缩小" onClick={() => world.current?.zoom(1 / 1.2)}>
          <Minus />
        </button>
      </div>
      {mode === 'selected' && !selected.length && <div className="toast">勾选候选后在此查看已选位姿</div>}
      {focus && (mode !== 'selected' || selected.includes(focus.id)) && (
        <div className="motion">
          <button title="预览进近" onClick={() => setPlay(!play)}>
            {play ? <StopCircle /> : <Play fill="currentColor" />}
          </button>
          <span>预抓取</span>
          <input
            type="range"
            aria-label="进近进度"
            min={0}
            max={100}
            value={Math.round(fraction * 100)}
            onChange={(e) => {
              setPlay(false)
              setFraction(+e.target.value / 100)
            }}
          />
          <span>抓取</span>
        </div>
      )}
      <div className="viewfoot">
        <span>
          <Crosshair /> 物体坐标系
        </span>
        <span>拖动旋转 · 右键平移 · 滚轮缩放</span>
      </div>
    </main>
  )
}
