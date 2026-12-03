import { jpegFrames } from './mjpeg.js'

const root = new URL('../', document.baseURI)
const url = path => new URL(path, root)
const byId = id => document.getElementById(id)
const stream = byId('stream')
const context = stream.getContext('2d', { alpha: false })
byId('snapshot').href = url('snapshot.jpg').href
const note = byId('stream-message')
const status = byId('status')
const feedback = byId('feedback')
const free = byId('free')
const writeButtons = document.querySelectorAll('[data-write]')
const cameraButtons = [...document.querySelectorAll('[data-camera]')]
const armTabs = document.querySelectorAll('[data-arm]')
const rows = new Map()
const arms = new Map()
const edited = new Set()
const fieldNames = ['az', 'el', 'dist']
const cameraLabels = { main: '主相机', wrist_l: '左腕', wrist_r: '右腕', free: '自由视角' }

let observed
let selectedArm = 'L'
let topology
let online = false
let pending = false
let polling = false
let writer = false
let requestingLock = false
let releaseLock
let currentStream
let lastFrame
let retryAt = 0
let reconnectDelay = 200
let generation = 0

function announce(message, error = false) {
  feedback.textContent = message
  feedback.classList.toggle('error', error)
}

function identifyState(value) {
  return Array.isArray(value?.acts) && value.acts.length > 0 && value.acts.every(act =>
    ['L', 'R'].includes(act.side) && ['joint', 'gripper'].includes(act.kind) &&
    [act.idx, act.min, act.max, act.cur, act.target].every(Number.isFinite) && act.min <= act.max
  ) && Array.isArray(value.cams) && value.free
}

function unlock() {
  releaseLock?.()
  releaseLock = undefined
  writer = false
}

function claimControl() {
  if (writer || requestingLock || document.hidden || !online) return
  if (!navigator.locks) {
    writer = true
    return
  }
  requestingLock = true
  void navigator.locks.request('piper-lab-mujoco-controls', { ifAvailable: true }, async lock => {
    if (!lock || document.hidden || !online) return
    writer = true
    paint()
    await new Promise(resolve => { releaseLock = resolve })
  }).catch(() => {
    announce('此标签页无法取得控制权，请重新打开工作台。', true)
  }).finally(() => { requestingLock = false })
}

function stateLabel(value, suffix, digits = 1) {
  return Number.isFinite(value) ? value.toFixed(digits) + suffix : '—'
}

function formatPoint(point) {
  return point?.map(value => stateLabel(value, '', 3)).join(' / ') ?? '—'
}

function createArm(side, acts) {
  const panel = document.createElement('fieldset')
  panel.className = 'arm'
  panel.dataset.side = side
  const legend = document.createElement('legend')
  legend.textContent = side === 'L' ? '左臂目标' : '右臂目标'
  panel.append(legend)

  const sorted = acts.filter(act => act.side === side).sort((a, b) => a.idx - b.idx)
  for (const [index, act] of sorted.entries()) {
    const gripper = act.kind === 'gripper'
    const label = gripper ? '夹爪 mm' : `J${index + 1} °`
    const row = document.createElement('div')
    row.className = 'axis-row'
    const caption = document.createElement('label')
    caption.htmlFor = `axis-${act.idx}`
    caption.textContent = label
    caption.title = act.joint
    const target = document.createElement('div')
    target.className = 'target'
    const slider = document.createElement('input')
    slider.type = 'range'
    slider.step = '0.1'
    slider.setAttribute('aria-label', label + '滑块')
    const number = document.createElement('input')
    number.id = caption.htmlFor
    number.type = 'number'
    number.step = 'any'
    number.dataset.axis = act.joint
    for (const input of [slider, number]) {
      input.min = String(act.min)
      input.max = String(act.max)
    }
    number.addEventListener('input', () => {
      edited.add(act.idx)
      if (number.value !== '') slider.value = number.value
    })
    slider.addEventListener('input', () => {
      edited.add(act.idx)
      number.value = slider.value
    })
    const actual = document.createElement('output')
    actual.dataset.axisFeedback = act.joint
    actual.setAttribute('aria-label', label + '实际值')
    target.append(slider, number)
    row.append(caption, target, actual)
    panel.append(row)
    rows.set(act.idx, { slider, number, actual })
  }

  const buttons = document.createElement('div')
  buttons.className = 'buttons'
  const submit = document.createElement('button')
  submit.type = 'button'
  submit.className = 'primary'
  submit.textContent = '下发目标'
  submit.onclick = () => void sendArm(side)
  const cancel = document.createElement('button')
  cancel.type = 'button'
  cancel.textContent = '同步目标值'
  cancel.onclick = () => {
    for (const a of sorted) edited.delete(a.idx)
    paint()
  }
  buttons.append(submit, cancel)
  panel.append(buttons)
  byId('arms').append(panel)
  arms.set(side, { panel, complete: sorted.filter(a => a.kind === 'joint').length === 6 && sorted.filter(a => a.kind === 'gripper').length === 1 })
}

function updateState(value) {
  observed = value
  const signature = JSON.stringify([value.scene, value.acts.map(a => [a.idx, a.joint, a.min, a.max])])
  if (signature !== topology) {
    topology = signature
    edited.clear()
    rows.clear()
    arms.clear()
    byId('arms').replaceChildren()
    for (const side of ['L', 'R']) createArm(side, value.acts)
  }
  paint()
}

function canWrite() {
  return online && writer && !pending && !document.hidden
}

function paint() {
  const live = online && lastFrame
  status.dataset.link = live ? 'live' : 'waiting'
  status.querySelector('span').textContent = live ? '视频已连接' : online ? '正在接入视频…' : '连接断开，重试中…'
  note.hidden = Boolean(live)
  note.textContent = online ? '正在连接 MJPEG 视频流…' : '正在重新连接 5090 工作站…'
  const writable = canWrite()
  for (const button of writeButtons) button.disabled = !writable
  byId('presets').disabled = !writable
  for (const [side, { panel, complete }] of arms) {
    panel.hidden = selectedArm !== side
    panel.disabled = !writable || !complete
  }
  for (const tab of armTabs) tab.setAttribute('aria-pressed', String(tab.dataset.arm === selectedArm))
  if (!observed) return

  byId('pause').textContent = observed.paused ? '继续' : '暂停'
  byId('run-state').textContent = !online ? '反馈离线' : !writer ? '只读 · 其他标签页正在控制' : observed.paused ? '已暂停' : '运行中'
  byId('fps').textContent = online ? stateLabel(observed.fps, ' fps') : '—'
  byId('clock').textContent = stateLabel(observed.sim_time, ' s', 2)
  byId('tcp-l').textContent = formatPoint(observed.tcp?.L)
  byId('tcp-r').textContent = formatPoint(observed.tcp?.R)
  byId('log').textContent = observed.logs?.join('\n') || '暂无日志'
  const activeCamera = observed.cam
  for (const button of cameraButtons) {
    button.setAttribute('aria-pressed', String(button.dataset.camera === activeCamera))
    button.disabled = !writable || !observed.cams.includes(button.dataset.camera)
  }
  free.hidden = activeCamera !== 'free'
  free.disabled = !writable
  for (const key of fieldNames) {
    const field = byId(key)
    if (field !== document.activeElement && field.dataset.draft !== 'true' && Number.isFinite(observed.free[key])) {
      field.value = observed.free[key].toFixed(key === 'dist' ? 2 : 1)
    }
  }
  for (const act of observed.acts) {
    const { actual, number, slider } = rows.get(act.idx)
    actual.textContent = stateLabel(act.cur, act.kind === 'joint' ? '°' : '')
    if (!edited.has(act.idx)) {
      number.value = act.target.toFixed(1)
      slider.value = act.target
    }
  }
}

async function poll() {
  if (polling || document.hidden || !navigator.onLine) return
  polling = true
  try {
    const response = await fetch(url('api/state'), { cache: 'no-store', signal: AbortSignal.timeout(900) })
    if (!response.ok) throw Error('状态接口不可用')
    const state = await response.json()
    if (!identifyState(state)) throw Error('状态格式不兼容')
    if (document.hidden || !navigator.onLine) return
    online = true
    claimControl()
    updateState(state)
    if (!currentStream && performance.now() >= retryAt) openStream()
  } catch {
    disconnect()
  } finally {
    polling = false
  }
}

function disconnect() {
  online = false
  unlock()
  currentStream?.abort()
  lastFrame = undefined
  paint()
}

function openStream() {
  const controller = new AbortController()
  currentStream = controller
  lastFrame = undefined
  paint()
  void consume(controller)
}

async function consume(controller) {
  const { signal } = controller
  let watchdog
  let nextJpeg
  let decoding = false
  const armWatchdog = () => {
    clearTimeout(watchdog)
    watchdog = setTimeout(() => controller.abort(), 1400)
  }
  async function paintNewest() {
    if (decoding) return
    decoding = true
    try {
      while (nextJpeg && !signal.aborted) {
        const newest = nextJpeg
        nextJpeg = undefined
        const image = await createImageBitmap(new Blob([newest], { type: 'image/jpeg' }))
        try {
          if (signal.aborted) return
          if (image.width !== stream.width || image.height !== stream.height) {
            stream.width = image.width
            stream.height = image.height
          }
          context.drawImage(image, 0, 0)
          stream.dataset.frame = String(++generation)
          if (!lastFrame) {
            lastFrame = true
            reconnectDelay = 200
            paint()
          }
          armWatchdog()
        } finally {
          image.close()
        }
      }
    } catch {
      controller.abort()
    } finally {
      decoding = false
    }
  }

  armWatchdog()
  try {
    const endpoint = url('stream.mjpg')
    endpoint.searchParams.set('connection', String(Date.now()))
    const response = await fetch(endpoint, { signal, cache: 'no-store' })
    if (!response.ok || !response.body || !response.headers.get('content-type')?.includes('multipart/x-mixed-replace')) throw Error('视频接口不可用')
    for await (const jpeg of jpegFrames(response.body)) {
      nextJpeg = jpeg
      void paintNewest()
    }
  } catch {
    // A stalled socket, network loss or decoder error all reconnect through poll().
  } finally {
    clearTimeout(watchdog)
    controller.abort()
    currentStream = undefined
    lastFrame = undefined
    retryAt = performance.now() + reconnectDelay
    reconnectDelay = Math.min(1400, reconnectDelay * 2)
    paint()
  }
}

async function write(path, payload, message, synced) {
  if (!canWrite()) return
  pending = true
  paint()
  try {
    const response = await fetch(url('api/' + path), {
      method: 'POST', signal: AbortSignal.timeout(1800),
      headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload),
    })
    const result = await response.json()
    if (!response.ok || !result.ok) throw Error(result.error || '工作站未接收命令')
    synced?.()
    announce(message)
  } catch (error) {
    announce('提交失败，请检查当前反馈后再试。' + (error instanceof Error ? ' ' + error.message : ''), true)
  } finally {
    pending = false
    paint()
    void poll()
  }
}

async function sendArm(side) {
  if (!canWrite() || !arms.get(side)?.complete) return
  const acts = observed.acts.filter(act => act.side === side).sort((a, b) => a.idx - b.idx)
  const targets = acts.map(act => {
    if (!edited.has(act.idx)) return act.target
    const input = rows.get(act.idx).number
    return input.value === '' ? NaN : Math.max(act.min, Math.min(act.max, input.valueAsNumber))
  })
  if (targets.some(target => !Number.isFinite(target))) {
    announce('请填入每个关节和夹爪的目标值。', true)
    return
  }
  const deg = targets.filter((_, i) => acts[i].kind === 'joint')
  const gripperMm = targets[acts.findIndex(act => act.kind === 'gripper')]
  await write('target', { side, deg, gripper_mm: gripperMm }, `已下发${side === 'L' ? '左' : '右'}臂目标`, () => {
    for (const act of acts) edited.delete(act.idx)
  })
}

for (const tab of armTabs) tab.onclick = () => { selectedArm = tab.dataset.arm; paint() }
for (const button of cameraButtons) button.onclick = () => void write('cam', { mode: button.dataset.camera }, '已切换至' + cameraLabels[button.dataset.camera])
for (const button of document.querySelectorAll('[data-preset]')) {
  button.onclick = () => void write('preset', { name: button.dataset.preset }, '已请求预设 · ' + button.textContent, () => edited.clear())
}
for (const name of fieldNames) byId(name).oninput = () => { byId(name).dataset.draft = 'true' }
byId('apply-free').onclick = () => {
  const values = fieldNames.map(key => byId(key).valueAsNumber)
  if (values.some(value => !Number.isFinite(value))) {
    announce('请填写三个自由视角参数。', true)
    return
  }
  const [az, el, dist] = values
  void write('cam', { mode: 'free', az, el, dist }, '已更新自由视角', () => {
    for (const name of fieldNames) delete byId(name).dataset.draft
  })
}
byId('pause').onclick = () => {
  if (!observed) return
  const paused = !observed.paused
  void write('control', { paused }, paused ? '已请求暂停' : '已请求继续')
}
byId('reset').onclick = () => void write('control', { reset: true }, '已请求重置场景', () => edited.clear())

window.addEventListener('offline', disconnect)
window.addEventListener('online', () => void poll())
window.addEventListener('pagehide', disconnect)
window.addEventListener('pageshow', () => void poll())
document.addEventListener('visibilitychange', () => {
  if (document.hidden) disconnect()
  else void poll()
})
setInterval(() => void poll(), 280)
void poll()
