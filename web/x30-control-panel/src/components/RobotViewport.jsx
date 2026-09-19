import { useEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import URDFLoader from 'urdf-loader'

const POSES = {
  stand: { hip: -0.65, knee: 1.30, z: 0 },
  crouch: { hip: -1.05, knee: 1.95, z: -0.14 },
  crawl: { hip: -1.38, knee: 2.40, z: -0.26 },
}

const LEG_PREFIXES = ['FL', 'FR', 'HL', 'HR']

export default function RobotViewport({ posture, active, velocity }) {
  const containerRef = useRef(null)
  const poseRef = useRef(POSES[posture])
  const [loadState, setLoadState] = useState('loading')
  poseRef.current = POSES[posture] || POSES.stand

  useEffect(() => {
    const container = containerRef.current
    if (!container) return undefined

    const scene = new THREE.Scene()
    const camera = new THREE.PerspectiveCamera(32, 1, 0.01, 100)
    camera.position.set(1.55, -1.65, 1.10)
    camera.up.set(0, 0, 1)

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true })
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    renderer.outputColorSpace = THREE.SRGBColorSpace
    renderer.shadowMap.enabled = true
    renderer.shadowMap.type = THREE.PCFSoftShadowMap
    container.appendChild(renderer.domElement)

    const controls = new OrbitControls(camera, renderer.domElement)
    controls.target.set(0, 0, 0.42)
    controls.enableDamping = true
    controls.enablePan = false
    controls.minDistance = 1.1
    controls.maxDistance = 3.2
    controls.minPolarAngle = 0.45
    controls.maxPolarAngle = 1.48

    const ambient = new THREE.HemisphereLight(0xffffff, 0x59635f, 1.5)
    scene.add(ambient)
    const key = new THREE.DirectionalLight(0xffffff, 2.6)
    key.position.set(2, -2, 4)
    key.castShadow = true
    scene.add(key)
    const rim = new THREE.DirectionalLight(0x48c6a8, 1.1)
    rim.position.set(-2, 2, 1.4)
    scene.add(rim)

    const floor = new THREE.Mesh(
      new THREE.CircleGeometry(0.78, 64),
      new THREE.MeshStandardMaterial({
        color: 0xdde4e1,
        roughness: 0.92,
        metalness: 0,
      }),
    )
    floor.receiveShadow = true
    floor.position.z = -0.012
    scene.add(floor)

    let robot = null
    let currentPose = { ...POSES.stand }
    const loader = new URDFLoader()
    loader.packages = { sentry_description: '/models/x30' }
    loader.load(
      '/models/x30/x30.urdf',
      (loadedRobot) => {
        robot = loadedRobot
        robot.traverse((child) => {
          if (child.isMesh) {
            child.castShadow = true
            child.receiveShadow = true
          }
        })
        scene.add(robot)
        setLoadState('ready')
      },
      undefined,
      () => setLoadState('error'),
    )

    const resize = () => {
      const { width, height } = container.getBoundingClientRect()
      if (!width || !height) return
      camera.aspect = width / height
      camera.updateProjectionMatrix()
      renderer.setSize(width, height, false)
    }
    const observer = new ResizeObserver(resize)
    observer.observe(container)
    resize()

    let frame = 0
    const clock = new THREE.Clock()
    const render = () => {
      const delta = Math.min(clock.getDelta(), 0.05)
      const target = poseRef.current
      const blend = 1 - Math.exp(-delta * 5.5)
      currentPose.hip += (target.hip - currentPose.hip) * blend
      currentPose.knee += (target.knee - currentPose.knee) * blend
      currentPose.z += (target.z - currentPose.z) * blend
      if (robot) {
        for (const prefix of LEG_PREFIXES) {
          robot.joints[`${prefix}_HipY_joint`]?.setJointValue(currentPose.hip)
          robot.joints[`${prefix}_Knee_joint`]?.setJointValue(currentPose.knee)
        }
        robot.position.z = currentPose.z
      }
      controls.update()
      renderer.render(scene, camera)
      frame = requestAnimationFrame(render)
    }
    render()

    return () => {
      cancelAnimationFrame(frame)
      observer.disconnect()
      controls.dispose()
      renderer.dispose()
      renderer.domElement.remove()
      scene.traverse((child) => {
        child.geometry?.dispose?.()
        if (Array.isArray(child.material)) {
          child.material.forEach((material) => material.dispose?.())
        } else {
          child.material?.dispose?.()
        }
      })
    }
  }, [])

  return (
    <div className="robot-view" ref={containerRef} data-load-state={loadState}>
      {loadState === 'loading' ? <span className="model-message">正在加载 X30 模型</span> : null}
      {loadState === 'error' ? <span className="model-message error">X30 模型加载失败</span> : null}
      <div className="robot-view-overlay" aria-hidden="true">
        <span className={active ? 'live' : ''}>{active ? 'COMMAND LIVE' : 'COMMAND HOLD'}</span>
        <span>v {velocity.linear.toFixed(2)} · ω {velocity.angular.toFixed(2)}</span>
      </div>
    </div>
  )
}
