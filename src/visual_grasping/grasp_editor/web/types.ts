export type Vec = [number, number, number]
export type Algorithm = 'axes' | 'graspgenx'
export interface Entry {
  position_m: Vec
  quaternion_xyzw: [number, number, number, number]
  opening_m: number
  approach_m: number
  score: number
  source: Algorithm
}
export type Proposal = Entry & { blocked: boolean }
export type Row = Proposal & { id: number; original: Proposal }
export type ObjectInfo = { key: string; extents: Vec; faces: number; revision: string; grasps: Proposal[] }
export interface Tool {
  model_url?: string
  palm_size_m: Vec
  palm_center_m: Vec
  mount_tcp_m: Vec
  finger_sweep_center_m: Vec
  finger_width_m: number
  finger_span_m: number
  finger_depth_m: number
  min_gap_m: number
  max_gap_m: number
  link_radius_m?: number
  open_angle_rad?: number
}
export type Catalog = { objects: string[]; tool: Tool; gripper: string; graspgenx: boolean }
export type ViewMode = 'one' | 'selected' | 'all'
export const nameOf = (key: string) =>
  (
    ({
      cube: '红色方块',
      bottle: '双色圆瓶',
      meat_can: '午餐肉罐头',
      mustard: '芥末酱瓶',
    }) as Record<string, string>
  )[key] ?? key

export function entry(row: Entry): Entry {
  const { position_m, quaternion_xyzw, opening_m, approach_m, source, score } = row
  return { position_m, quaternion_xyzw, opening_m, approach_m, source, score }
}

export async function request<T>(path: string, method = 'GET', data?: unknown): Promise<T> {
  const response = await fetch('/api/' + path, {
    method,
    headers: data && !(data instanceof File) ? { 'Content-Type': 'application/json' } : {},
    body: data instanceof File ? data : JSON.stringify(data),
  })
  if (!response.ok) {
    const error = await response.json().catch(() => null)
    throw new Error(typeof error?.detail === 'string' ? error.detail : '请求失败，请检查参数和服务。')
  }
  return response.json()
}
