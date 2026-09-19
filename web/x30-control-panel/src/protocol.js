export const VELOCITY_LIMITS = Object.freeze({
  linear: { min: -0.3, max: 0.3, step: 0.01, unit: 'm/s' },
  angular: { min: -1.2, max: 1.2, step: 0.05, unit: 'rad/s' },
})

export const POSTURES = Object.freeze([
  { id: 'stand', label: '起立', command: 'StandUp' },
  { id: 'crouch', label: '蹲下', command: 'LieDown' },
  { id: 'crawl', label: '匍匐', command: 'Crawl' },
])

export function clamp(value, minimum, maximum) {
  return Math.min(maximum, Math.max(minimum, Number(value) || 0))
}

export function createCommand(type, payload = {}) {
  return {
    type,
    protocol: 'x30-control.v1',
    timestamp: new Date().toISOString(),
    ...payload,
  }
}
