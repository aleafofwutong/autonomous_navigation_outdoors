import { ArrowDownToLine, ChevronsDown, MoveUp } from 'lucide-react'

import { POSTURES } from '../protocol.js'

const ICONS = {
  stand: MoveUp,
  crouch: ArrowDownToLine,
  crawl: ChevronsDown,
}

export function PostureControl({
  currentPosture,
  selectedPosture,
  disabled,
  pending,
  onSelect,
  onApply,
}) {
  const currentLabel = POSTURES.find((item) => item.id === currentPosture)?.label
    || currentPosture

  return (
    <section className="panel posture-panel" aria-labelledby="posture-title">
      <div className="panel-heading">
        <div>
          <h2 id="posture-title">姿态控制</h2>
          <p>当前：{currentLabel}</p>
        </div>
      </div>

      <div className="posture-options" role="radiogroup" aria-label="选择目标姿态">
        {POSTURES.map((posture) => {
          const Icon = ICONS[posture.id]
          const selected = selectedPosture === posture.id
          return (
            <button
              className={`posture-option ${selected ? 'selected' : ''}`}
              type="button"
              role="radio"
              aria-checked={selected}
              key={posture.id}
              disabled={disabled || pending}
              onClick={() => onSelect(posture.id)}
            >
              <Icon aria-hidden="true" />
              <span>{posture.label}</span>
              <small>{posture.command}</small>
            </button>
          )
        })}
      </div>

      <button
        className="primary-command"
        type="button"
        disabled={disabled || pending || selectedPosture === currentPosture}
        onClick={onApply}
      >
        {pending ? '姿态切换中…' : '执行姿态'}
      </button>
    </section>
  )
}
