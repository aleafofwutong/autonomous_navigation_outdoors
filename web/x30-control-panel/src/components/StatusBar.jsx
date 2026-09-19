import { Activity, Radio, ShieldCheck } from 'lucide-react'

const CONNECTION_LABELS = {
  demo: '演示模式',
  connecting: '正在连接',
  connected: '链路正常',
  disconnected: '未连接',
  error: '连接错误',
}

export function StatusBar({ connectionStatus, posture, moving, estop }) {
  const connectionTone = connectionStatus === 'connected'
    ? 'ok'
    : connectionStatus === 'demo'
      ? 'info'
      : connectionStatus === 'connecting'
        ? 'warn'
        : 'bad'

  return (
    <section className="status-strip" aria-label="机器人状态摘要">
      <div className="status-item">
        <Radio aria-hidden="true" />
        <span>连接</span>
        <strong className={`status-value ${connectionTone}`}>
          {CONNECTION_LABELS[connectionStatus]}
        </strong>
      </div>
      <div className="status-item">
        <ShieldCheck aria-hidden="true" />
        <span>安全状态</span>
        <strong className={`status-value ${estop ? 'bad' : 'ok'}`}>
          {estop ? '急停锁定' : '允许操作'}
        </strong>
      </div>
      <div className="status-item">
        <Activity aria-hidden="true" />
        <span>当前状态</span>
        <strong className={`status-value ${moving ? 'warn' : 'neutral'}`}>
          {moving ? '运动中' : posture}
        </strong>
      </div>
    </section>
  )
}
