import { useCallback, useEffect, useRef, useState } from 'react'

import { createCommand } from '../protocol.js'

const STORAGE_KEY = 'x30-control-panel.settings.v1'
const DEFAULT_SETTINGS = Object.freeze({
  mode: 'demo',
  endpoint: 'ws://127.0.0.1:8766/control',
})

function loadSettings() {
  try {
    return { ...DEFAULT_SETTINGS, ...JSON.parse(localStorage.getItem(STORAGE_KEY)) }
  } catch {
    return DEFAULT_SETTINGS
  }
}

export function useRobotSession(onInboundMessage) {
  const [settings, setSettings] = useState(loadSettings)
  const [status, setStatus] = useState(
    settings.mode === 'demo' ? 'demo' : 'disconnected',
  )
  const socketRef = useRef(null)
  const inboundRef = useRef(onInboundMessage)
  inboundRef.current = onInboundMessage

  const send = useCallback((message) => {
    if (settings.mode === 'demo') return true
    const socket = socketRef.current
    if (!socket || socket.readyState !== WebSocket.OPEN) return false
    socket.send(JSON.stringify(message))
    return true
  }, [settings.mode])

  const disconnect = useCallback((reason = 'operator_disconnect') => {
    const socket = socketRef.current
    if (socket?.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify(createCommand('velocity.stop', { reason })))
    }
    socket?.close(1000, reason)
    socketRef.current = null
    setStatus(settings.mode === 'demo' ? 'demo' : 'disconnected')
  }, [settings.mode])

  const connect = useCallback(() => {
    if (settings.mode === 'demo') {
      setStatus('demo')
      return
    }
    disconnect('reconnect')
    setStatus('connecting')
    const socket = new WebSocket(settings.endpoint)
    socketRef.current = socket
    socket.addEventListener('open', () => {
      setStatus('connected')
      socket.send(JSON.stringify(createCommand('session.hello', {
        client: 'x30-control-panel',
      })))
    })
    socket.addEventListener('message', (event) => {
      try {
        inboundRef.current?.(JSON.parse(event.data))
      } catch {
        inboundRef.current?.({ type: 'session.error', message: '消息格式无效' })
      }
    })
    socket.addEventListener('error', () => setStatus('error'))
    socket.addEventListener('close', () => {
      socketRef.current = null
      setStatus('disconnected')
    })
  }, [disconnect, settings.endpoint, settings.mode])

  const updateSettings = useCallback((nextSettings) => {
    const normalized = {
      mode: nextSettings.mode === 'remote' ? 'remote' : 'demo',
      endpoint: String(nextSettings.endpoint || DEFAULT_SETTINGS.endpoint),
    }
    localStorage.setItem(STORAGE_KEY, JSON.stringify(normalized))
    setSettings(normalized)
    setStatus(normalized.mode === 'demo' ? 'demo' : 'disconnected')
  }, [])

  useEffect(() => () => {
    const socket = socketRef.current
    if (socket?.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify(createCommand('velocity.stop', {
        reason: 'page_unload',
      })))
    }
    socket?.close()
  }, [])

  return {
    settings,
    status,
    send,
    connect,
    disconnect,
    updateSettings,
  }
}
