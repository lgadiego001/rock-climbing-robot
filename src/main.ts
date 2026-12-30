import { AmbientLight, DirectionalLight } from 'three'

import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'

import camera from './core/camera'
import { controls } from './core/orbit-control'
import { renderer, scene } from './core/renderer'
import { startGame, updateGame } from './game'
import { Kinematics } from './kinematics'
import { setupWall } from './wall'
import './style.css'

const loader = new GLTFLoader()

// Lights
const ambientLight = new AmbientLight(0xFFFFFF, 0.5)
scene.add(ambientLight)

const directionalLight = new DirectionalLight('#ffffff', 1)
directionalLight.castShadow = true
directionalLight.shadow.mapSize.set(1024, 1024)
directionalLight.shadow.camera.far = 15
directionalLight.shadow.normalBias = 0.05
directionalLight.position.set(0.25, 2, 2.25)

scene.add(directionalLight)

const wallReady = setupWall(
  '/rock-climbing-robot/climbing holds yup.glb',
  '/rock-climbing-robot/route3.txt',
  1.0,
  1.5,
)

const bearReady = new Promise<Kinematics>((resolve, reject) => {
  loader.load(
    '/rock-climbing-robot/taiwan bear.glb',
    (gltf) => {
      const bear = gltf.scene.children[0]
      scene.add(bear)

      bear.position.set(0, 1.0, -6.5)
      bear.updateMatrixWorld(true)

      const bearKinematics = new Kinematics(bear, false)

      // Set the directions for turns
      {
        const q = bearKinematics.getCurrentStateConfig()
        q.RJoint_Back_Lower_Z_L = (q.RJoint_Back_Lower_Z_L as number) + Math.PI / 4
        q.RJoint_Back_Lower_Z_R = (q.RJoint_Back_Lower_Z_R as number) - Math.PI / 4
        q.RJoint_Front_Lower_Z_L
          = (q.RJoint_Front_Lower_Z_L as number) - Math.PI / 8
        q.RJoint_Front_Lower_Z_R
          = (q.RJoint_Front_Lower_Z_R as number) + Math.PI / 8
        bearKinematics.setConfiguration(q)
        bear.updateMatrixWorld(true)
      }

      resolve(bearKinematics)
    },
    undefined,
    reject,
  )
})

const gameReady = Promise.all([wallReady, bearReady]).then(
  ([wallResult, bearKinematics]) => {
    const [wall, route] = wallResult
    scene.add(wall)
    scene.updateMatrixWorld(true)
    startGame(bearKinematics, route.holds)
  },
)

gameReady.catch((error) => {
  console.error('Failed to start the game:', error)
})

camera.position.set(0, 22, -6.5)
controls.target.set(0, 0, -1.5)
camera.updateProjectionMatrix()
controls.update()

const loop = () => {
  controls.update()
  updateGame(performance.now())
  renderer.render(scene, camera)
  requestAnimationFrame(loop)
}

loop()
