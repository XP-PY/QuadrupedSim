import * as T from 'three'
import { OrbitControls } from './OrbitControls.js'

// MuJoCo and this camera both use Z up. The server sends mesh frames, not body frames.
export async function createViewer(parts, onSelect) {
  const box = document.querySelector('#viewport')
  const label = document.querySelector('#axisLabel')
  const renderer = new T.WebGLRenderer({alpha:true, antialias:true})
  renderer.setPixelRatio(Math.min(2, devicePixelRatio))
  const canvas = renderer.domElement
  box.append(canvas)
  const scene = new T.Scene()
  const camera = new T.OrthographicCamera(-1,1,1,-1,0.01,40)
  camera.up.set(0,0,1)
  const orbit = new OrbitControls(camera,canvas)
  orbit.minZoom = 0.25
  orbit.maxZoom = 12
  const light = new T.DirectionalLight(0xffffff,2.15)
  light.position.set(4,-3,7)
  const fill = new T.DirectionalLight(0xc7dbff,1.6)
  fill.position.set(-4,3,3)
  scene.add(new T.HemisphereLight(0xffffff,0xb5c6de,1.9), light, fill)
  const grid = new T.GridHelper(6,60,0x97b2d5,0xbcd1ea)
  grid.rotation.x = Math.PI/2
  grid.material.transparent = true
  grid.material.opacity = 0.38
  grid.visible = false
  scene.add(grid)
  const response = await fetch('/geometry')
  if (!response.ok) throw new Error('Model request failed.')
  const bytes = await response.arrayBuffer()
  let offset = 0
  const meshes = parts.map(({axis,vertices,faces})=>{
    const geometry = new T.BufferGeometry()
    geometry.setAttribute('position',new T.BufferAttribute(new Float32Array(bytes,offset,vertices*3),3))
    offset += vertices*12
    geometry.setIndex(new T.BufferAttribute(new Uint32Array(bytes,offset,faces*3),1))
    offset += faces*12
    geometry.computeVertexNormals()
    geometry.computeBoundingBox()
    const base = axis===null ? 0x9daec1 : [0x586e89,0x8496ac,0x53647a,0x242f43][axis%4]
    const mesh = new T.Mesh(geometry,new T.MeshStandardMaterial({color:base,roughness:0.65,metalness:0.21}))
    mesh.userData = {axis,base}
    mesh.matrixAutoUpdate = false
    mesh.visible = false
    scene.add(mesh)
    return mesh
  })
  const ghosts = []
  function place(mesh,[x,y,z,...r]){
    mesh.visible = true
    mesh.matrix.set(r[0],r[1],r[2],x,r[3],r[4],r[5],y,r[6],r[7],r[8],z,0,0,0,1)
    mesh.matrixWorldNeedsUpdate=true
  }
  function overlay(pose){
    if (pose && !ghosts.length){
      const material=new T.MeshBasicMaterial({color:0x00b98b,transparent:true,opacity:.38,depthWrite:false})
      meshes.forEach((mesh,i)=>{
        if (mesh.userData.axis===null) return
        const ghost=new T.Mesh(mesh.geometry,material)
        ghost.matrixAutoUpdate=false
        ghosts[i]=ghost
        scene.add(ghost)
      })
    }
    ghosts.forEach((mesh,i)=>{
      if (pose) place(mesh,pose.parts[i])
      else mesh.visible=false
    })
  }
  const marker = new T.Mesh(new T.SphereGeometry(0.013,18,12),
    new T.MeshBasicMaterial({color:0x2063eb,depthTest:false}))
  marker.renderOrder = 3
  marker.visible = false
  scene.add(marker)
  const up = new T.Vector3(0,1,0)
  const spoke = new T.Mesh(new T.CylinderGeometry(.005,.005,.064,10),
    new T.MeshBasicMaterial({color:0x54edc5,depthTest:false}))
  spoke.visible = false
  spoke.renderOrder = 2
  scene.add(spoke)
  let fit = true, width = 1.6, height = 1.3
  const target = new T.Vector3()
  function draw(){
    renderer.render(scene,camera)
    if (marker.visible) {
      const p = marker.position.clone().project(camera)
      label.style.left = Math.max(4,Math.min(box.clientWidth-label.offsetWidth-5,(p.x+1)*box.clientWidth/2+10))+'px'
      label.style.top = Math.max(3,Math.min(box.clientHeight-30,(1-p.y)*box.clientHeight/2-30))+'px'
      label.hidden = Math.abs(p.x)>1 || Math.abs(p.y)>1
    }
  }
  function resize(){
    const w = box.clientWidth, h = box.clientHeight
    if (!w || !h) return
    const aspect = w/h, half = Math.max(height,width/aspect)/2
    Object.assign(camera,{left:-half*aspect,right:half*aspect,top:half,bottom:-half})
    camera.updateProjectionMatrix()
    renderer.setSize(w,h)
    draw()
  }
  function view(direction){
    orbit.target.copy(target)
    camera.position.copy(target).add(direction)
    camera.zoom = 1
    orbit.update()
    resize()
  }
  function home(){ view(new T.Vector3(2.3,-4.5,2.05)) }
  document.querySelector('#home').onclick = home
  document.querySelector('#side').onclick = ()=>view(new T.Vector3(0,-5,0))
  document.querySelector('#top').onclick = ()=>view(new T.Vector3(0,-0.001,5))
  orbit.addEventListener('change', draw)
  new ResizeObserver(resize).observe(box)
  const ray = new T.Raycaster()
  let down
  canvas.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY]})
  canvas.addEventListener('pointerup',e=>{
    if (!down || Math.hypot(e.clientX-down[0],e.clientY-down[1])>4 || !marker.visible) return
    const rect = canvas.getBoundingClientRect()
    ray.setFromCamera({x:(e.clientX-rect.left)*2/rect.width-1,y:1-(e.clientY-rect.top)*2/rect.height},camera)
    const hit = ray.intersectObjects(meshes,false)[0]?.object.userData.axis
    if (Number.isInteger(hit)) onSelect(hit)
  })
  return {
    clear(){
      marker.visible = grid.visible = false
      meshes.forEach(m=>m.visible=false)
      overlay(null)
      spoke.visible = false
      label.textContent=''
      fit = true
      draw()
    },
    update(pose, selected, name, targetPose){
      const bounds = new T.Box3()
      overlay(targetPose)
      pose.parts.forEach((frame,i)=>{
        const mesh = meshes[i]
        place(mesh,frame)
        mesh.material.color.setHex(mesh.userData.axis===selected ? 0x2266e4 : mesh.userData.base)
        bounds.union(mesh.geometry.boundingBox.clone().applyMatrix4(mesh.matrix))
      })
      marker.position.fromArray(pose.anchors[selected])
      spoke.visible = selected%4===3
      if (spoke.visible){
        const radial = new T.Vector3().fromArray(pose.spokes[Math.floor(selected/4)]).normalize()
        spoke.position.copy(marker.position).addScaledVector(radial,.048)
        spoke.quaternion.setFromUnitVectors(up,radial)
      }
      label.textContent=name
      marker.visible = grid.visible = true
      if (fit) {
        const size=bounds.getSize(new T.Vector3())
        bounds.getCenter(target)
        grid.position.z=bounds.min.z-0.015
        width = size.x+0.6*size.y+0.08
        height = size.z+0.45*size.y+0.32
        fit = false
        home()
      }
      draw()
    }
  }
}
