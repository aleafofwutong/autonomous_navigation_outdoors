import { Radio, X } from 'lucide-react'
import { useState } from 'react'

export function ConnectionDialog({ settings, onClose, onSave }) {
  const [draft, setDraft] = useState(settings)

  return (
    <div className="modal-backdrop" role="presentation" onMouseDown={onClose}>
      <section
        className="connection-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="connection-title"
        onMouseDown={(event) => event.stopPropagation()}
      >
        <div className="dialog-heading">
          <div>
            <h2 id="connection-title">连接设置</h2>
            <p>远程模式只连接兼容的安全网关</p>
          </div>
          <button className="icon-button" type="button" onClick={onClose} aria-label="关闭">
            <X aria-hidden="true" />
          </button>
        </div>

        <div className="mode-control" role="radiogroup" aria-label="连接模式">
          <button
            type="button"
            role="radio"
            aria-checked={draft.mode === 'demo'}
            className={draft.mode === 'demo' ? 'selected' : ''}
            onClick={() => setDraft((current) => ({ ...current, mode: 'demo' }))}
          >
            演示模式
          </button>
          <button
            type="button"
            role="radio"
            aria-checked={draft.mode === 'remote'}
            className={draft.mode === 'remote' ? 'selected' : ''}
            onClick={() => setDraft((current) => ({ ...current, mode: 'remote' }))}
          >
            WebSocket
          </button>
        </div>

        <label className="endpoint-field">
          <span>网关地址</span>
          <input
            type="url"
            value={draft.endpoint}
            disabled={draft.mode === 'demo'}
            onChange={(event) => setDraft((current) => ({
              ...current,
              endpoint: event.target.value,
            }))}
          />
        </label>

        <button
          className="primary-command"
          type="button"
          onClick={() => onSave(draft)}
        >
          <Radio aria-hidden="true" />
          应用连接设置
        </button>
      </section>
    </div>
  )
}
