import type { Object3D } from 'three'
import type { JointAngles, Kinematics, Rot3Angles } from './kinematics'

import {
  Mesh,
  MeshBasicMaterial,
  Raycaster,
  RingGeometry,
  SphereGeometry,
  Vector2,
  Vector3,
} from 'three'
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js'
import camera from './core/camera'
import { controls } from './core/orbit-control'
import { renderer, scene } from './core/renderer'
import { marker_on_off } from './wall'

// ---------------------------------------------------------------------------
// Game configuration
// ---------------------------------------------------------------------------

interface LimbDef {
  effector: string
  label: string
  kind: 'hand' | 'foot'
}

const LIMBS: LimbDef[] = [
  { effector: 'Effector_Front_L', label: 'Front-left hand', kind: 'hand' },
  { effector: 'Effector_Front_R', label: 'Front-right hand', kind: 'hand' },
  { effector: 'Effector_Back_L', label: 'Back-left foot', kind: 'foot' },
  { effector: 'Effector_Back_R', label: 'Back-right foot', kind: 'foot' },
]

const HAND_EFFECTORS = ['Effector_Front_L', 'Effector_Front_R']

const COLOR_HAND = '#38bdf8'
const COLOR_FOOT = '#fbbf24'
const COLOR_SELECTED = '#22c55e'
const COLOR_FAIL = '#ef4444'

const IK_ALPHA = 0.5
const IK_ITER = 120
const IK_OK_SQ = 0.01 // squared distance the IK must reach for a move to work
const IK_STICK_SQ = 0.02 // looser threshold used for the initial stick-on
const IK_LIMIT_SQ = 0.0025 // solver stop threshold
const BODY_X_LIMIT = 4.5 // how far the hips may travel sideways
const BODY_Z_MIN = -9 // and along the wall ...
const BODY_Z_MAX = 6.5 // ... between these bounds
const BODY_TILT_LIMIT = 0.45 // rad of roll/pitch allowed
const BODY_YAW_LIMIT = 1.2 // rad of yaw allowed
const TOP_ROW_TOLERANCE = 0.75 // holds this close to the wall top count as the top row

// Approximate shoulder-to-paw reach per limb kind, used for the hint ring.
const REACH = { hand: 1.6, foot: 2.5 } as const

type Selection = { kind: 'limb', effector: string } | { kind: 'body' } | null

interface MoveAnim {
  from: JointAngles
  to: JointAngles
  start: number
  duration: number
  effector: string
  hold: Object3D
}

// ---------------------------------------------------------------------------
// Game state
// ---------------------------------------------------------------------------

let kin: Kinematics | null = null
let holds: Object3D[] = []
let holdSet = new Set<Object3D>()
let started = false
let busy = false // an animated move is in progress
let won = false
let moves = 0
let selected: Selection = null
let anim: MoveAnim | null = null
let topZ = 0

let gizmo: TransformControls | null = null
let gizmoHelper: Object3D | null = null
let gizmoActive = false
let gizmoMode: 'translate' | 'rotate' = 'translate'
let rootMoved = false
let rootY0 = 1

const pickers = new Map<string, Mesh>()
const pickerMeshes: Mesh[] = []
const attachMap = new Map<string, Object3D>() // effector -> hold it is on
const occupancy = new Map<Object3D, number>() // hold -> how many paws are on it

const ray = new Raycaster()
const ndc = new Vector2()
let hoverRing: Mesh | null = null
let reachRing: Mesh | null = null
let down: { x: number, y: number } | null = null

let msgEl!: HTMLElement
let movesEl!: HTMLElement
let winOverlayEl!: HTMLElement
let winTextEl!: HTMLElement

// ---------------------------------------------------------------------------
// HUD
// ---------------------------------------------------------------------------

function defaultMsg(): string {
  return 'Click a paw/hand, then click a hold. Click bare rock to release a paw. Click the body for the move/rotate gizmo.'
}

const GIZMO_MSG
  = 'Body selected — drag the gizmo arrows/rings to move or rotate the bear (T / R). Esc or click bare rock to finish.'

function buildHud(): void {
  const el = document.createElement('div')
  el.id = 'hud'
  el.innerHTML = `
    <div class="hud-panel">
      <div class="hud-msg" id="hud-msg"></div>
      <div class="hud-row">
        <span class="hud-moves">Moves: <b id="hud-moves">0</b></span>
        <button id="hud-mode-translate" class="hidden">Move (T)</button>
        <button id="hud-mode-rotate" class="hidden">Rotate (R)</button>
        <button id="hud-deselect">Deselect</button>
        <button id="hud-restart">Restart</button>
      </div>
    </div>
    <div id="win-overlay" class="hidden">
      <div class="win-card">
        <h1>🧗 Top-out! 🐻</h1>
        <p id="win-text"></p>
        <button id="win-again">Play again</button>
      </div>
    </div>
  `
  document.body.appendChild(el)

  msgEl = document.getElementById('hud-msg') as HTMLElement
  movesEl = document.getElementById('hud-moves') as HTMLElement
  winOverlayEl = document.getElementById('win-overlay') as HTMLElement
  winTextEl = document.getElementById('win-text') as HTMLElement

  document.getElementById('hud-deselect')!.addEventListener('click', () => {
    if (!busy) {
      if (gizmoActive) {
        endGizmo()
      }
      else {
        setSel(null)
      }
    }
  })
  document.getElementById('hud-mode-translate')!.addEventListener('click', () => {
    setGizmoMode('translate')
  })
  document.getElementById('hud-mode-rotate')!.addEventListener('click', () => {
    setGizmoMode('rotate')
  })
  document.getElementById('hud-restart')!.addEventListener('click', () => location.reload())
  document.getElementById('win-again')!.addEventListener('click', () => location.reload())
}

function msg(text: string, tone: 'info' | 'ok' | 'warn' = 'info'): void {
  msgEl.textContent = text
  msgEl.className = tone === 'info' ? 'hud-msg' : `hud-msg hud-msg-${tone}`
}

function setSel(sel: Selection): void {
  selected = sel
  refreshPickerColors()
  updateReachRing()
  if (sel === null) {
    if (hoverRing) {
      hoverRing.visible = false
    }
    msg(defaultMsg())
  }
  else if (sel.kind === 'limb') {
    msg(`${labelOf(sel.effector)} selected — click a hold inside the ring`)
  }
  else {
    msg(GIZMO_MSG)
  }
}

// Translucent ring showing how far the selected paw can reach from the body.
function updateReachRing(): void {
  if (!reachRing) {
    return
  }
  const k = kin
  if (selected?.kind === 'limb' && k) {
    const eff = selected.effector
    const def = LIMBS.find(l => l.effector === eff)
    const kind = def?.kind ?? 'hand'
    reachRing.position.set(k.root.position.x, 0.05, k.root.position.z)
    reachRing.scale.setScalar(REACH[kind])
    ;(reachRing.material as MeshBasicMaterial).color.set(
      kind === 'hand' ? COLOR_HAND : COLOR_FOOT,
    )
    reachRing.visible = true
  }
  else {
    reachRing.visible = false
  }
}

function shoulderOf(eff: string): Vector3 {
  const k = kin as Kinematics
  const side = eff.endsWith('_L') ? 'L' : 'R'
  const front = eff.includes('Front') ? 'Front' : 'Back'
  return k.map[`RJoint_${front}_Upper_XYZ_${side}`].getWorldPosition(new Vector3())
}

function labelOf(eff: string): string {
  return LIMBS.find(l => l.effector === eff)?.label ?? eff
}

// ---------------------------------------------------------------------------
// Pickers (clickable paw/hand markers) and hover ring
// ---------------------------------------------------------------------------

function makePickers(): void {
  const k = kin as Kinematics
  const sphere = new SphereGeometry(0.14, 24, 16)
  for (const limb of LIMBS) {
    const effObj = k.map[limb.effector]
    if (!effObj) {
      continue
    }
    const mesh = new Mesh(
      sphere,
      new MeshBasicMaterial({
        color: limb.kind === 'hand' ? COLOR_HAND : COLOR_FOOT,
        transparent: true,
        opacity: 0.7,
        depthTest: false,
      }),
    )
    mesh.name = `picker_${limb.effector}`
    mesh.userData.effector = limb.effector
    mesh.renderOrder = 999
    effObj.add(mesh)
    pickers.set(limb.effector, mesh)
    pickerMeshes.push(mesh)
  }
}

function makeHoverRing(): void {
  hoverRing = new Mesh(
    new RingGeometry(0.16, 0.24, 40),
    new MeshBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.9 }),
  )
  hoverRing.rotation.x = -Math.PI / 2
  hoverRing.visible = false
  scene.add(hoverRing)
}

function makeReachRing(): void {
  reachRing = new Mesh(
    new RingGeometry(0.97, 1.0, 72),
    new MeshBasicMaterial({
      color: COLOR_HAND,
      transparent: true,
      opacity: 0.45,
    }),
  )
  reachRing.rotation.x = -Math.PI / 2
  reachRing.visible = false
  scene.add(reachRing)
}

function refreshPickerColors(): void {
  for (const [eff, mesh] of pickers) {
    const mat = mesh.material as MeshBasicMaterial
    const kind = LIMBS.find(l => l.effector === eff)?.kind ?? 'hand'
    const isSel = selected?.kind === 'limb' && selected.effector === eff
    mat.color.set(isSel ? COLOR_SELECTED : kind === 'hand' ? COLOR_HAND : COLOR_FOOT)
    mat.opacity = isSel ? 0.9 : 0.7
    if (!isSel) {
      mesh.scale.setScalar(1)
    }
  }
}

function flashPicker(eff: string): void {
  const mesh = pickers.get(eff)
  if (!mesh) {
    return
  }
  ;(mesh.material as MeshBasicMaterial).color.set(COLOR_FAIL)
  window.setTimeout(() => refreshPickerColors(), 400)
}

// ---------------------------------------------------------------------------
// Raycasting helpers
// ---------------------------------------------------------------------------

function setRay(ev: PointerEvent): void {
  const rect = renderer.domElement.getBoundingClientRect()
  ndc.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1
  ndc.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1
  ray.setFromCamera(ndc, camera)
}

function holdFromObject(obj: Object3D | null): Object3D | null {
  let o = obj
  while (o) {
    if (holdSet.has(o)) {
      return o
    }
    o = o.parent
  }
  return null
}

function raycastHold(): Object3D | null {
  const hits = ray.intersectObjects(holds, true)
  for (const hit of hits) {
    const h = holdFromObject(hit.object)
    if (h) {
      return h
    }
  }
  return null
}

function raycastBody(): boolean {
  const k = kin as Kinematics
  return ray
    .intersectObject(k.root, true)
    .some(hit => !hit.object.name.startsWith('picker_'))
}

// ---------------------------------------------------------------------------
// Kinematics / moves
// ---------------------------------------------------------------------------

function lerpJoint(a: JointAngles, b: JointAngles, t: number): JointAngles {
  const q: JointAngles = {}
  for (const key in b) {
    const bv = b[key]
    const av = a[key]
    if (typeof bv === 'object' && bv !== null) {
      const bb = bv as Rot3Angles
      const aa = av as Rot3Angles
      q[key] = {
        x: aa.x + (bb.x - aa.x) * t,
        y: aa.y + (bb.y - aa.y) * t,
        z: aa.z + (bb.z - aa.z) * t,
      }
    }
    else {
      const aa = av as number
      const bb = bv as number
      q[key] = aa + (bb - aa) * t
    }
  }
  return q
}

function tryMove(eff: string, hold: Object3D): void {
  const k = kin as Kinematics

  const already = attachMap.get(eff)
  if (already === hold) {
    msg(`${labelOf(eff)} is already on that hold.`)
    return
  }

  const q = k.getCurrentStateConfig()
  const target = hold.getWorldPosition(new Vector3())
  const [q2, err] = k.inverseKinematics(
    q,
    eff,
    target,
    k.root.matrixWorld,
    IK_ALPHA,
    IK_LIMIT_SQ,
    IK_ITER,
  )

  if (err.lengthSq() <= IK_OK_SQ) {
    busy = true
    anim = {
      from: q,
      to: q2,
      start: performance.now(),
      duration: 400,
      effector: eff,
      hold,
    }
    msg(`${labelOf(eff)} moving…`, 'ok')
    if (hoverRing) {
      hoverRing.visible = false
    }
  }
  else {
    flashPicker(eff)
    const def = LIMBS.find(l => l.effector === eff)
    const kind = def?.kind ?? 'hand'
    const d = shoulderOf(eff).distanceTo(target)
    msg(
      `Out of reach — hold is ${d.toFixed(2)}m from the ${kind} shoulder (reach ~${REACH[kind].toFixed(1)}m). Shift hips closer or lead with a foot.`,
      'warn',
    )
  }
}

// ---------------------------------------------------------------------------
// Body gizmo: translate / rotate the bear with TransformControls
// ---------------------------------------------------------------------------

function clamp(v: number, lo: number, hi: number): number {
  return Math.min(Math.max(v, lo), hi)
}

// Keeps the body inside the legal play volume while the gizmo drags it.
function clampRoot(): void {
  const k = kin as Kinematics
  const root = k.root
  root.position.x = clamp(root.position.x, -BODY_X_LIMIT, BODY_X_LIMIT)
  root.position.z = clamp(root.position.z, BODY_Z_MIN, BODY_Z_MAX)
  root.position.y = rootY0
  root.rotation.x = clamp(root.rotation.x, -BODY_TILT_LIMIT, BODY_TILT_LIMIT)
  root.rotation.y = clamp(root.rotation.y, -BODY_YAW_LIMIT, BODY_YAW_LIMIT)
  root.rotation.z = clamp(root.rotation.z, -BODY_TILT_LIMIT, BODY_TILT_LIMIT)
  rootMoved = true
}

function showModeButtons(on: boolean): void {
  const t = document.getElementById('hud-mode-translate') as HTMLElement
  const r = document.getElementById('hud-mode-rotate') as HTMLElement
  t.classList.toggle('hidden', !on)
  r.classList.toggle('hidden', !on)
  t.classList.toggle('active', on && gizmoMode === 'translate')
  r.classList.toggle('active', on && gizmoMode === 'rotate')
}

function setGizmoMode(mode: 'translate' | 'rotate'): void {
  gizmoMode = mode
  if (gizmo && gizmoActive) {
    gizmo.setMode(mode)
    // No vertical dragging: the bear stays on the board (yaw ring stays in rotate mode).
    gizmo.showY = mode === 'rotate'
  }
  showModeButtons(gizmoActive)
}

function startGizmo(): void {
  const k = kin as Kinematics
  rootY0 = k.root.position.y
  if (!gizmo) {
    gizmo = new TransformControls(camera, renderer.domElement)
    gizmo.addEventListener('dragging-changed', (event) => {
      const value = (event as unknown as { value: boolean }).value
      controls.enabled = !value
      if (value || !gizmoActive || !rootMoved) {
        return
      }
      // Drag finished: paws try to re-grip their holds at the new pose.
      resolveAttachedPaws()
    })
    gizmo.addEventListener('objectChange', () => {
      clampRoot()
    })
    gizmoHelper = gizmo.getHelper()
    scene.add(gizmoHelper)
  }
  gizmoActive = true
  gizmo.attach(k.root)
  gizmo.setMode(gizmoMode)
  gizmo.showY = gizmoMode === 'rotate'
  if (gizmoHelper) {
    gizmoHelper.visible = true
  }
  showModeButtons(true)
  setSel({ kind: 'body' })
  msg(GIZMO_MSG)
}

function endGizmo(): void {
  if (!gizmoActive) {
    return
  }
  gizmoActive = false
  if (gizmo) {
    gizmo.detach()
  }
  if (gizmoHelper) {
    gizmoHelper.visible = false
  }
  controls.enabled = true
  showModeButtons(false)
  setSel(null)
  if (rootMoved) {
    resolveAttachedPaws()
  }
  else {
    msg('Gizmo closed.')
  }
}

// After the body moved, every attached paw solves back onto its hold;
// paws that cannot follow slip off instead of deadlocking the game.
function resolveAttachedPaws(): void {
  const k = kin as Kinematics
  k.root.updateMatrixWorld(true)
  const attached = [...attachMap.entries()]
  const slipped: string[] = []
  let qcur = k.getCurrentStateConfig()
  for (const [eff, hold] of attached) {
    const tgt = hold.getWorldPosition(new Vector3())
    const [q2, err] = k.inverseKinematics(
      qcur,
      eff,
      tgt,
      k.root.matrixWorld,
      IK_ALPHA,
      IK_LIMIT_SQ,
      80,
    )
    if (err.lengthSq() > IK_OK_SQ) {
      slipped.push(labelOf(eff))
      releaseHold(hold)
      attachMap.delete(eff)
      continue
    }
    qcur = q2
  }

  k.setConfiguration(qcur)
  rootMoved = false
  moves += 1
  movesEl.textContent = String(moves)
  if (slipped.length > 0) {
    const list = slipped.length > 1
      ? `${slipped.slice(0, -1).join(', ')} and ${slipped[slipped.length - 1]}`
      : slipped[0]
    msg(`The ${list} slipped off while you moved the body! Reposition it.`, 'warn')
  }
  else if (attached.length > 0) {
    msg('Body placed — all paws re-gripped.', 'ok')
  }
  else {
    msg('Body placed.', 'ok')
  }
}

function finalizeMove(a: MoveAnim): void {
  const prev = attachMap.get(a.effector)
  if (prev && prev !== a.hold) {
    releaseHold(prev)
  }
  attachMap.set(a.effector, a.hold)
  occupyHold(a.hold)

  moves += 1
  movesEl.textContent = String(moves)
  setSel(null)
  msg(`${labelOf(a.effector)} attached to a hold.`, 'ok')
  checkWin()
}

function occupyHold(hold: Object3D): void {
  occupancy.set(hold, (occupancy.get(hold) ?? 0) + 1)
  marker_on_off(hold, true)
}

function releaseHold(hold: Object3D): void {
  const n = Math.max((occupancy.get(hold) ?? 1) - 1, 0)
  occupancy.set(hold, n)
  marker_on_off(hold, n > 0)
}

function checkWin(): void {
  if (gizmoActive) {
    endGizmo()
  }

  const tmp = new Vector3()
  const topHands = HAND_EFFECTORS.filter((e) => {
    const h = attachMap.get(e)
    return h !== undefined && h.getWorldPosition(tmp).z >= topZ - TOP_ROW_TOLERANCE
  })

  if (topHands.length === HAND_EFFECTORS.length) {
    won = true
    winTextEl.textContent = `The Taiwan bear topped out in ${moves} moves! 🎉`
    winOverlayEl.classList.remove('hidden')
    for (const m of pickerMeshes) {
      m.visible = false
    }
    if (hoverRing) {
      hoverRing.visible = false
    }
    if (reachRing) {
      reachRing.visible = false
    }
    renderer.domElement.style.cursor = 'default'
  }
  else if (topHands.length === 1) {
    msg(
      `${labelOf(topHands[0])} is on the top row! Reach up with the other hand to top out.`,
      'ok',
    )
  }
}

// ---------------------------------------------------------------------------
// Initial stick-on: snap all four paws onto the closest holds they can reach
// ---------------------------------------------------------------------------

function initialAttach(): void {
  const k = kin as Kinematics
  for (const h of holds) {
    marker_on_off(h, false)
  }

  for (const limb of LIMBS) {
    const effObj = k.map[limb.effector]
    if (!effObj) {
      continue
    }
    const pos = effObj.getWorldPosition(new Vector3())
    const candidates = holds
      .map(h => ({ h, d: h.getWorldPosition(new Vector3()).distanceToSquared(pos) }))
      .sort((a, b) => a.d - b.d)
      .slice(0, 8)

    for (const c of candidates) {
      const tgt = c.h.getWorldPosition(new Vector3())
      const [q2, err] = k.inverseKinematics(
        k.getCurrentStateConfig(),
        limb.effector,
        tgt,
        k.root.matrixWorld,
        IK_ALPHA,
        IK_LIMIT_SQ,
        80,
      )
      if (err.lengthSq() <= IK_STICK_SQ) {
        k.setConfiguration(q2)
        attachMap.set(limb.effector, c.h)
        occupyHold(c.h)
        break
      }
    }
  }
  k.root.updateMatrixWorld(true)
}

// ---------------------------------------------------------------------------
// Pointer input
// ---------------------------------------------------------------------------

function handleClick(ev: PointerEvent): void {
  if (!started || won || busy) {
    return
  }
  setRay(ev)

  // 0. While the body gizmo is active, clicks on the gizmo itself are
  // ignored, clicks on the bear keep it open, anything else closes it.
  // Only Mesh hits count: the gizmo contains huge invisible helper Lines
  // (scale 1e6) that THREE's raycaster still tests, which would make the
  // whole screen count as "gizmo".
  if (gizmoActive) {
    const onGizmo = gizmoHelper
      ? ray
          .intersectObject(gizmoHelper, true)
          .some(hit => hit.object.type === 'Mesh')
      : false
    if (onGizmo) {
      return
    }
    if (!raycastBody()) {
      endGizmo()
    }
    return
  }

  // 1. Picking a paw/hand marker.
  const pickerHit = ray.intersectObjects(pickerMeshes)[0]
  if (pickerHit) {
    const eff = pickerHit.object.userData.effector as string
    if (selected?.kind === 'limb' && selected.effector === eff) {
      setSel(null)
    }
    else { setSel({ kind: 'limb', effector: eff }) }
    return
  }

  // 2. Selected limb + clicked hold -> move.
  const holdHit = raycastHold()
  if (holdHit && selected?.kind === 'limb') {
    tryMove(selected.effector, holdHit)
    return
  }

  // 3. Clicked a hold without a selection -> nudge the player.
  if (holdHit) {
    msg('Click a paw/hand first, then click a hold.', 'warn')
    return
  }

  // 4. Clicked the bear body -> open the move/rotate gizmo.
  if (raycastBody()) {
    startGizmo()
    return
  }

  // 5. Clicked bare rock with a paw selected: release it from its hold.
  if (selected?.kind === 'limb') {
    const eff = selected.effector
    const held = attachMap.get(eff)
    if (held) {
      releaseHold(held)
      attachMap.delete(eff)
      setSel(null)
      msg(`${labelOf(eff)} released.`, 'warn')
      return
    }
  }

  setSel(null)
}

function handleHover(ev: PointerEvent): void {
  if (!started || won || busy || gizmoActive) {
    return
  }
  setRay(ev)

  let pointer = false
  let ringTarget: Vector3 | null = null

  const pickerHit = ray.intersectObjects(pickerMeshes)[0]
  if (pickerHit) {
    pointer = true
  }
  else if (selected?.kind === 'limb') {
    const h = raycastHold()
    if (h) {
      ringTarget = h.getWorldPosition(new Vector3())
      pointer = true
    }
  }
  else if (raycastBody()) {
    pointer = true
  }

  if (ringTarget && hoverRing) {
    hoverRing.position.set(ringTarget.x, ringTarget.y + 0.1, ringTarget.z)
    hoverRing.visible = true
  }
  else if (hoverRing) {
    hoverRing.visible = false
  }

  renderer.domElement.style.cursor = pointer ? 'pointer' : 'default'
}

function addPointerListeners(): void {
  const canvas = renderer.domElement
  canvas.addEventListener('pointerdown', (ev) => {
    down = { x: ev.clientX, y: ev.clientY }
  })
  canvas.addEventListener('pointerup', (ev) => {
    if (!down) {
      return
    }
    const moved = Math.hypot(ev.clientX - down.x, ev.clientY - down.y) > 6
    down = null
    if (!moved) {
      handleClick(ev)
    }
  })
  canvas.addEventListener('pointermove', handleHover)

  window.addEventListener('keydown', (ev) => {
    if (!gizmoActive) {
      return
    }
    if (ev.key === 'Escape') {
      endGizmo()
    }
    else if (ev.key === 't' || ev.key === 'T') {
      setGizmoMode('translate')
    }
    else if (ev.key === 'r' || ev.key === 'R') {
      setGizmoMode('rotate')
    }
  })
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

export function startGame(bearKinematics: Kinematics, holdList: Object3D[]): void {
  kin = bearKinematics
  holds = holdList
  holdSet = new Set(holds)

  buildHud()
  makePickers()
  makeHoverRing()
  makeReachRing()

  topZ = Math.max(...holds.map(h => h.getWorldPosition(new Vector3()).z))

  initialAttach()
  msg(defaultMsg())
  addPointerListeners()
  started = true

  // Dev-only handle so the game can be driven/inspected from the console.
  if (import.meta.env.DEV) {
    ;(window as unknown as Record<string, unknown>).bearGame = {
      get kin() { return kin },
      get holds() { return holds },
      get pickers() { return pickers },
      get attachMap() { return attachMap },
      get selected() { return selected },
      get busy() { return busy },
      get won() { return won },
      get camera() { return camera },
      get gizmoActive() { return gizmoActive },
      get gizmo() { return gizmo },
    }
  }
}

export function updateGame(now: number): void {
  if (!started || !kin) {
    return
  }

  if (anim) {
    const p = Math.min(1, (now - anim.start) / anim.duration)
    const eased = 1 - (1 - p) ** 3
    kin.setConfiguration(lerpJoint(anim.from, anim.to, eased))
    if (p >= 1) {
      const done = anim
      anim = null
      busy = false
      finalizeMove(done)
    }
  }

  const selEff = selected?.kind === 'limb' ? selected.effector : null
  for (const [eff, mesh] of pickers) {
    if (!won && eff === selEff) {
      mesh.scale.setScalar(1 + 0.25 * Math.sin(now / 150))
    }
    else { mesh.scale.setScalar(1) }
  }
}
