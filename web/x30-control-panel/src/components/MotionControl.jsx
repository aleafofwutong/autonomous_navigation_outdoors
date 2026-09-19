import { Minus, Plus, RotateCcw, Send, Square } from 'lucide-react'

import { clamp, VELOCITY_LIMITS } from '../protocol.js'

function MotionAxis({ label, value, axis, onChange, disabled }) {
  const config = VELOCITY_LIMITS[axis]
  const setValue = (next) => onChange(axis, clamp(next, config.min, config.max))

  return (
    <div className="motion-axis">
      <div className="axis-heading">
        <label htmlFor={`${axis}-range`}>{label}</label>
        <div className="number-field">
          <input
            aria-label={`${label}数值`}
            type="number"
            value={value.toFixed(2)}
            min={config.min}
            max={config.max}
            step={config.step}
            disabled={disabled}
            onChange={(event) => setValue(event.target.value)}
          />
          <span>{config.unit}</span>
        </div>
      </div>
      <div className="range-row">
        <button
          className="icon-button"
          type="button"
          title={`降低${label}`}
          aria-label={`降低${label}`}
          disabled={disabled}
          onClick={() => setValue(value - config.step)}
        >
          <Minus aria-hidden="true" />
        </button>
        <input
          id={`${axis}-range`}
          className={`range range-${axis}`}
          type="range"
          value={value}
          min={config.min}
          max={config.max}
          step={config.step}
          disabled={disabled}
          onChange={(event) => setValue(event.target.value)}
        />
        <button
          className="icon-button"
          type="button"
          title={`提高${label}`}
          aria-label={`提高${label}`}
          disabled={disabled}
          onClick={() => setValue(value + config.step)}
        >
          <Plus aria-hidden="true" />
        </button>
      </div>
      <div className="range-scale" aria-hidden="true">
        <span>{config.min.toFixed(1)}</span>
        <span>0</span>
        <span>+{config.max.toFixed(1)}</span>
      </div>
    </div>
  )
}

export function MotionControl({
  velocity,
  disabled,
  active,
  onVelocityChange,
  onReset,
  onDeadmanStart,
  onDeadmanStop,
}) {
  return (
    <section className="panel motion-panel" aria-labelledby="motion-title">
      <div className="panel-heading motion-heading">
        <div>
          <h2 id="motion-title">运动指令</h2>
          <p>设置目标值后，按住发送</p>
        </div>
        <button
          className="text-icon-button"
          type="button"
          disabled={disabled}
          onClick={onReset}
        >
          <RotateCcw aria-hidden="true" />
          归零
        </button>
      </div>

      <MotionAxis
        label="线速度"
        axis="linear"
        value={velocity.linear}
        disabled={disabled}
        onChange={onVelocityChange}
      />
      <MotionAxis
        label="角速度"
        axis="angular"
        value={velocity.angular}
        disabled={disabled}
        onChange={onVelocityChange}
      />

      <button
        className={`deadman-button ${active ? 'active' : ''}`}
        type="button"
        disabled={disabled}
        onPointerDown={onDeadmanStart}
        onPointerUp={onDeadmanStop}
        onPointerCancel={onDeadmanStop}
        onPointerLeave={active ? onDeadmanStop : undefined}
        onContextMenu={(event) => event.preventDefault()}
      >
        {active ? <Square aria-hidden="true" /> : <Send aria-hidden="true" />}
        <span>{active ? '松开立即停止' : '按住发送指令'}</span>
      </button>
    </section>
  )
}
