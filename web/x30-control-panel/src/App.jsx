import { lazy, Suspense, useCallback, useEffect, useMemo, useRef, useState } from 'react'
import { OctagonX, Settings, ShieldAlert, Unplug, Wifi } from 'lucide-react'

import { CommandLog } from './components/CommandLog.jsx'
import { ConnectionDialog } from './components/ConnectionDialog.jsx'
import { MotionControl } from './components/MotionControl.jsx'
import { PostureControl } from './components/PostureControl.jsx'
import { StatusBar } from './components/StatusBar.jsx'
import { useRobotSession } from './hooks/useRobotSession.js'
import { createCommand, POSTURES } from './protocol.js'

const RobotViewport = lazy(() => import('./components/RobotViewport.jsx'))

const POSTURE_LABELS = Object.fromEntries(POSTURES.map(({ id, label }) => [id, label]))

function nowLabel() {
  return new Intl.DateTimeFormat('zh-CN', {
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
    hour12: false,
  }).format(new Date())
}

export default function App() {
  const [posture, setPosture] = useState('stand')
  const [selectedPosture, setSelectedPosture] = useState('stand')
  const [posturePending, setPosturePending] = useState(false)
  const [velocity, setVelocity] = useState({ linear: 0, angular: 0 })
  const [deadmanActive, setDeadmanActive] = useState(false)
  const [estop, setEstop] = useState(false)
  const [settingsOpen, setSettingsOpen] = useState(false)
  const nextLogId = useRef(1)
  const [logs, setLogs] = useState(() => [{
    id: 0,
    time: nowLabel(),
    kind: 'SYSTEM',
    level: 'neutral',
    message: '控制台已启动，当前未连接实机',
  }])

  const appendLog = useCallback((kind, message, level = 'neutral') => {
    setLogs((current) => [{
      id: nextLogId.current++,
      time: nowLabel(),
      kind,
      level,
      message,
    }, ...current].slice(0, 6))
  }, [])

  const handleInbound = useCallback((message) => {
    if (message.type === 'robot.state') {
      if (message.posture in POSTURE_LABELS) {
        setPosture(message.posture)
        if (message.posture !== 'stand') {
          setDeadmanActive(false)
          setVelocity({ linear: 0, angular: 0 })
        }
        if (posturePending && message.posture === selectedPosture) {
          setPosturePending(false)
          appendLog('POSTURE', `${POSTURE_LABELS[message.posture]}状态已确认`, 'ok')
        }
      }
      if (typeof message.estop === 'boolean') {
        setEstop(message.estop)
        if (message.estop) {
          setDeadmanActive(false)
          setVelocity({ linear: 0, angular: 0 })
        }
      }
    }
    if (message.type === 'session.error') {
      appendLog('ERROR', message.message || '网关返回错误', 'bad')
    }
  }, [appendLog, posturePending, selectedPosture])

  const {
    settings,
    status: sessionStatus,
    send,
    connect,
    disconnect,
    updateSettings,
  } = useRobotSession(handleInbound)
  const ready = sessionStatus === 'demo' || sessionStatus === 'connected'
  const controlsDisabled = !ready || estop || posturePending

  const sendStop = useCallback((reason) => {
    setDeadmanActive(false)
    send(createCommand('velocity.stop', { reason }))
  }, [send])

  useEffect(() => {
    const stopForLostFocus = () => sendStop('window_blur')
    const stopForHiddenPage = () => {
      if (document.hidden) sendStop('page_hidden')
    }
    window.addEventListener('blur', stopForLostFocus)
    document.addEventListener('visibilitychange', stopForHiddenPage)
    return () => {
      window.removeEventListener('blur', stopForLostFocus)
      document.removeEventListener('visibilitychange', stopForHiddenPage)
    }
  }, [sendStop])

  useEffect(() => {
    if (!deadmanActive) return undefined
    const publish = () => send(createCommand('velocity.command', {
      linear_mps: velocity.linear,
      angular_radps: velocity.angular,
      deadman: true,
    }))
    publish()
    const timer = window.setInterval(publish, 100)
    return () => window.clearInterval(timer)
  }, [deadmanActive, send, velocity.angular, velocity.linear])

  const applyPosture = useCallback(() => {
    if (controlsDisabled || selectedPosture === posture) return
    const target = selectedPosture
    const label = POSTURE_LABELS[target]
    setPosturePending(true)
    setVelocity({ linear: 0, angular: 0 })
    sendStop('posture_change')
    const accepted = send(createCommand('posture.command', {
      posture: target,
      command: POSTURES.find((item) => item.id === target)?.command,
    }))
    if (!accepted) {
      setPosturePending(false)
      appendLog('REJECTED', '姿态命令未发送：控制链路不可用', 'bad')
      return
    }
    appendLog('POSTURE', `请求切换为${label}`, 'info')
    window.setTimeout(() => {
      if (settings.mode === 'demo') {
        setPosture(target)
        setPosturePending(false)
        appendLog('POSTURE', `${label}状态已确认`, 'ok')
        return
      }
      setPosturePending((pending) => {
        if (pending) appendLog('TIMEOUT', `${label}姿态确认超时`, 'bad')
        return false
      })
    }, settings.mode === 'demo' ? 650 : 4500)
  }, [appendLog, controlsDisabled, posture, selectedPosture, send, sendStop, settings.mode])

  const setVelocityAxis = useCallback((axis, value) => {
    setVelocity((current) => ({ ...current, [axis]: value }))
  }, [])

  const resetVelocity = useCallback(() => {
    sendStop('operator_zero')
    setVelocity({ linear: 0, angular: 0 })
    appendLog('MOTION', '目标速度已归零', 'neutral')
  }, [appendLog, sendStop])

  const startDeadman = useCallback((event) => {
    if (controlsDisabled) return
    event.currentTarget.setPointerCapture?.(event.pointerId)
    setDeadmanActive(true)
    appendLog(
      'MOTION',
      `发送 v=${velocity.linear.toFixed(2)} m/s，ω=${velocity.angular.toFixed(2)} rad/s`,
      'warn',
    )
  }, [appendLog, controlsDisabled, velocity.angular, velocity.linear])

  const stopDeadman = useCallback(() => {
    if (!deadmanActive) return
    sendStop('deadman_released')
    appendLog('MOTION', '按压已释放，发送停止', 'ok')
  }, [appendLog, deadmanActive, sendStop])

  const latchEstop = useCallback(() => {
    setEstop(true)
    setVelocity({ linear: 0, angular: 0 })
    sendStop('emergency_stop')
    send(createCommand('emergency.stop', { latched: true }))
    appendLog('E-STOP', '急停已锁定，所有运动输出归零', 'bad')
  }, [appendLog, send, sendStop])

  const resetEstop = useCallback(() => {
    setEstop(false)
    setVelocity({ linear: 0, angular: 0 })
    send(createCommand('emergency.stop', { latched: false }))
    appendLog('E-STOP', '界面急停已复位，速度保持为零', 'warn')
  }, [appendLog, send])

  const connectionAction = useMemo(() => {
    if (settings.mode === 'demo') return null
    if (sessionStatus === 'connected' || sessionStatus === 'connecting') {
      return {
        label: '断开',
        Icon: Unplug,
        onClick: () => {
          disconnect()
          appendLog('LINK', '已断开 WebSocket 网关', 'warn')
        },
      }
    }
    return {
      label: '连接',
      Icon: Wifi,
      onClick: () => {
        connect()
        appendLog('LINK', `连接 ${settings.endpoint}`, 'info')
      },
    }
  }, [appendLog, connect, disconnect, sessionStatus, settings.endpoint, settings.mode])

  const saveConnectionSettings = useCallback((nextSettings) => {
    sendStop('connection_settings_changed')
    disconnect('connection_settings_changed')
    updateSettings(nextSettings)
    setSettingsOpen(false)
    appendLog(
      'LINK',
      nextSettings.mode === 'demo' ? '已切换到演示模式' : '已保存远程网关，等待手动连接',
      'info',
    )
  }, [appendLog, disconnect, sendStop, updateSettings])

  return (
    <div className="app-shell">
      <header className="topbar">
        <div className="brand-block">
          <div className="brand-mark" aria-hidden="true">X30</div>
          <div>
            <h1>X30 运动控制台</h1>
            <p>姿态与速度控制</p>
          </div>
        </div>
        <div className="topbar-actions">
          {connectionAction ? (
            <button className="text-icon-button" type="button" onClick={connectionAction.onClick}>
              <connectionAction.Icon aria-hidden="true" />
              {connectionAction.label}
            </button>
          ) : null}
          <button
            className="icon-button"
            type="button"
            aria-label="连接设置"
            title="连接设置"
            onClick={() => setSettingsOpen(true)}
          >
            <Settings aria-hidden="true" />
          </button>
          <button className="estop-button" type="button" disabled={estop} onClick={latchEstop}>
            <OctagonX aria-hidden="true" />
            急停
          </button>
        </div>
      </header>

      <main>
        <StatusBar
          connectionStatus={sessionStatus}
          posture={POSTURE_LABELS[posture]}
          moving={deadmanActive}
          estop={estop}
        />

        {estop ? (
          <div className="estop-banner" role="alert">
            <ShieldAlert aria-hidden="true" />
            <span>急停已锁定。复位后速度仍保持为零。</span>
            <button type="button" onClick={resetEstop}>复位急停</button>
          </div>
        ) : null}

        <div className="control-grid">
          <PostureControl
            currentPosture={posture}
            selectedPosture={selectedPosture}
            disabled={!ready || estop}
            pending={posturePending}
            onSelect={setSelectedPosture}
            onApply={applyPosture}
          />

          <MotionControl
            velocity={velocity}
            disabled={controlsDisabled || posture !== 'stand'}
            active={deadmanActive}
            onVelocityChange={setVelocityAxis}
            onReset={resetVelocity}
            onDeadmanStart={startDeadman}
            onDeadmanStop={stopDeadman}
          />

          <section className="panel robot-panel" aria-labelledby="robot-title">
            <div className="panel-heading robot-heading">
              <div>
                <h2 id="robot-title">机器人姿态</h2>
                <p>拖动查看模型 · 滚轮缩放</p>
              </div>
              <span className={`posture-readout ${deadmanActive ? 'active' : ''}`}>
                {POSTURE_LABELS[posture]}
              </span>
            </div>
            <Suspense fallback={<div className="model-fallback">正在加载 X30 模型</div>}>
              <RobotViewport posture={posture} active={deadmanActive} velocity={velocity} />
            </Suspense>
          </section>
        </div>

        <CommandLog entries={logs} />
      </main>

      <footer className="footer-bar">
        <span>协议：x30-control.v1</span>
        <span>{settings.mode === 'demo' ? '未连接实机' : settings.endpoint}</span>
      </footer>

      {settingsOpen ? (
        <ConnectionDialog
          settings={settings}
          onClose={() => setSettingsOpen(false)}
          onSave={saveConnectionSettings}
        />
      ) : null}
    </div>
  )
}
