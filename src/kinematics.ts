import { Matrix4, Object3D, Vector3 } from 'three'
import { calcForwardKinematics } from './taiwanbear_kinematics'
// import { Vector } from 'three/examples/jsm/Addons.js'

interface Rot3Angles {
  x: number
  y: number
  z: number
}

interface JointAngles {
  [key: string]: number | Rot3Angles
}

interface NameChildMap {
  [key: string]: Object3D
}

interface LinkTransformations {
  [id: string]: Matrix4
}

function sortObjectKeys<T extends Record<string, any>>(obj: T): T {
  return Object.keys(obj)
    .sort()
    .reduce((sortedObj, key) => {
      (sortedObj as any)[key] = obj[key]
      return sortedObj
    }, {} as T)
}

function isDictionary(obj: unknown): obj is Record<string, unknown> {
  return typeof obj === 'object' && obj !== null && !Array.isArray(obj)
}

class Kinematics {
  root: Object3D
  map: NameChildMap
  homePositionConfig: JointAngles
  homePositionFwd: LinkTransformations
  qConfigIndex: { [key: string]: number }
  qConfigIndexReversed: string[]
  qConfigLength: number
  yup: boolean

  constructor(root: Object3D, yup: boolean = false) {
    this.root = root
    this.yup = yup

    this.map = sortObjectKeys(this.getNameChildMap(this.root))
    const [ind, indRev] = this.calcQConfigIndex(this.map)
    this.qConfigIndex = ind
    this.qConfigIndexReversed = indRev
    this.qConfigLength = this.qConfigIndexReversed.length

    {
      const q = this.getCurrentStateConfig()
      q.RJoint_Back_Lower_Z_L = (q.RJoint_Back_Lower_Z_L as number) + Math.PI / 4
      q.RJoint_Back_Lower_Z_R = (q.RJoint_Back_Lower_Z_R as number) - Math.PI / 4
      q.RJoint_Front_Lower_Z_L
        = (q.RJoint_Front_Lower_Z_L as number) - Math.PI / 8
      q.RJoint_Front_Lower_Z_R
        = (q.RJoint_Front_Lower_Z_R as number) + Math.PI / 8
      this.homePositionConfig = q
    }

    this.homePositionFwd = this.forwardKinematics(this.homePositionConfig, new Matrix4())
  }

  calcQConfigIndex(map: NameChildMap): [{ [key: string]: number }, string[]] {
    const qConfigIndex: { [key: string]: number } = {}
    const qConfigIndexReversed: string[] = []

    let count = 0
    for (const joint in map) {
      if (joint.includes('_XYZ_')) {
        qConfigIndex[`${joint}/` + `x`] = count
        qConfigIndexReversed.push(`${joint}/` + `x`)
        count = count + 1

        qConfigIndex[`${joint}/` + `y`] = count
        qConfigIndexReversed.push(`${joint}/` + `y`)
        count = count + 1

        qConfigIndex[`${joint}/` + `z`] = count
        qConfigIndexReversed.push(`${joint}/` + `z`)
        count = count + 1
      }
      else if (joint.includes('_Z_')) {
        qConfigIndex[joint] = count
        qConfigIndexReversed.push(joint)
        count = count + 1
      }
    }

    return [qConfigIndex, qConfigIndexReversed]
  }

  forwardKinematics_old(q: JointAngles, A: Matrix4): LinkTransformations {
    // console.log(`forwardKinematics q: ${JSON.stringify(q)}`);
    const q2 = q

    return calcForwardKinematics(q2, A)
  }

  forwardKinematicsRec(
    root: Object3D,
    q: JointAngles,
    A: Matrix4,
    links: LinkTransformations,
  ): LinkTransformations {
    links[root.name] = root.matrixWorld.clone()
    for (const c of root.children) {
      this.forwardKinematicsRec(c, q, A, links)
    }
    return links
  }

  forwardKinematics(q: JointAngles, A: Matrix4): LinkTransformations {
    const links: LinkTransformations = {}
    const q_old = this.getCurrentStateConfig()
    this.setConfiguration(q)

    this.forwardKinematicsRec(this.root, q, A, links)

    this.setConfiguration(q_old)
    return links
  }

  qConfigStringToIndex(label: string) {
    return this.qConfigIndex[label]
  }

  calcJacobian(
    q: JointAngles,
    joint: string,
    pos: Vector3,
    dq: number,
    A: Matrix4,
  ) {
    const cVec = this.configToVector(q)
    const jac: Array<Vector3> = new Array<Vector3>()

    for (let i = 0; i < this.qConfigLength; i++) {
      const vec = [...cVec]
      vec[i] = vec[i] + dq
      const q2 = this.vectorToConfig(vec)
      const fwd2 = this.forwardKinematics(q2, A)
      const m2 = fwd2[joint]
      const pos2 = this.getPosition(m2)

      const diff = pos2.clone()
      diff.sub(pos)
      diff.divideScalar(dq)

      jac.push(diff)
    }

    return jac
  }

  getPosition(m: Matrix4) {
    const me = m.elements

    return new Vector3(me[0 + 3 * 4], me[1 + 3 * 4], me[2 + 3 * 4])
  }

  // Solves (A)x = b for a 3x3 system by Gaussian elimination with
  // partial pivoting. Returns null when the matrix is singular.
  solveLinear3(a: number[][], b: Vector3): Vector3 | null {
    const m = [
      [a[0][0], a[0][1], a[0][2], b.x],
      [a[1][0], a[1][1], a[1][2], b.y],
      [a[2][0], a[2][1], a[2][2], b.z],
    ]

    for (let col = 0; col < 3; col++) {
      let piv = col
      for (let r = col + 1; r < 3; r++) {
        if (Math.abs(m[r][col]) > Math.abs(m[piv][col])) {
          piv = r
        }
      }
      if (Math.abs(m[piv][col]) < 1e-12) {
        return null
      }
      const tmpRow = m[col]
      m[col] = m[piv]
      m[piv] = tmpRow

      for (let r = col + 1; r < 3; r++) {
        const f = m[r][col] / m[col][col]
        for (let c = col; c < 4; c++) {
          m[r][c] -= f * m[col][c]
        }
      }
    }

    const x = [0, 0, 0]
    for (let r = 2; r >= 0; r--) {
      let s = m[r][3]
      for (let c = r + 1; c < 3; c++) {
        s -= m[r][c] * x[c]
      }
      x[r] = s / m[r][r]
    }

    return new Vector3(x[0], x[1], x[2])
  }

  inverseKinematics(
    q: JointAngles,
    joint: string,
    target: Vector3,
    A: Matrix4,
    alpha: number = 0.5,
    limit: number = 0.0001,
    maxIterations: number = 100,
  ): [JointAngles, Vector3, number, LinkTransformations] {
    let dErr = new Vector3(1000, 1000, 1000)
    const dq = 0.05
    const damping = 0.1
    const maxStep = 0.25
    let count = 0
    const vec = this.configToVector(q)
    let fwd2 = this.forwardKinematics(this.vectorToConfig(vec), A)

    // Damped least squares: delta_q = J^T (J J^T + lambda^2 I)^-1 error.
    // Converges for arbitrary targets instead of only tiny incremental steps.
    while (dErr.lengthSq() >= limit && count++ < maxIterations) {
      const q2 = this.vectorToConfig(vec)
      fwd2 = this.forwardKinematics(q2, A)

      const pos = this.getPosition(fwd2[joint])
      dErr = new Vector3(target.x - pos.x, target.y - pos.y, target.z - pos.z)

      const jac = this.calcJacobian(q2, joint, pos, dq, A)

      // Accumulate J J^T (3x3) and damp the diagonal.
      const a: number[][] = [
        [0, 0, 0],
        [0, 0, 0],
        [0, 0, 0],
      ]
      for (const col of jac) {
        a[0][0] += col.x * col.x
        a[0][1] += col.x * col.y
        a[0][2] += col.x * col.z
        a[1][0] += col.y * col.x
        a[1][1] += col.y * col.y
        a[1][2] += col.y * col.z
        a[2][0] += col.z * col.x
        a[2][1] += col.z * col.y
        a[2][2] += col.z * col.z
      }
      a[0][0] += damping * damping
      a[1][1] += damping * damping
      a[2][2] += damping * damping

      const x = this.solveLinear3(a, dErr)
      if (!x) {
        break
      }

      for (let i = 0; i < this.qConfigLength; i++) {
        const jj = jac[i]
        let d = alpha * (jj.x * x.x + jj.y * x.y + jj.z * x.z)
        if (d > maxStep) {
          d = maxStep
        }
        else if (d < -maxStep) {
          d = -maxStep
        }
        vec[i] = vec[i] + d
      }
    }

    return [this.vectorToConfig(vec), dErr, count, fwd2]
  }

  getNameChildMap(obj: Object3D): NameChildMap {
    const map: NameChildMap = {}
    obj.traverse((child) => {
      if (child instanceof Object3D) {
        const name = child.name
        map[name] = child
      }
    })
    return map
  }

  configToVector(q: JointAngles) {
    const vec: number[] = Array.from({ length: this.qConfigLength }).fill(
      -1000,
    ) as number[]
    for (const joint in q) {
      const qv = q[joint]
      if (isDictionary(qv)) {
        const qc = qv as Rot3Angles
        vec[this.qConfigIndex[`${joint}/` + `x`]] = qc.x
        vec[this.qConfigIndex[`${joint}/` + `y`]] = qc.y
        vec[this.qConfigIndex[`${joint}/` + `z`]] = qc.z
      }
      else {
        vec[this.qConfigIndex[joint]] = qv as number
      }
    }

    return vec
  }

  vectorToConfig(vec: number[]) {
    const q: JointAngles = {}

    for (let i = 0; i < vec.length; i++) {
      const jLabel = this.qConfigIndexReversed[i]
      if (jLabel.endsWith('/x')) {
        if (q[jLabel.substring(0, jLabel.length - 2)] === undefined) {
          q[jLabel.substring(0, jLabel.length - 2)] = {} as Rot3Angles
        }
        (q[jLabel.substring(0, jLabel.length - 2)] as Rot3Angles).x = vec[i]
      }
      else if (jLabel.endsWith('/y')) {
        if (q[jLabel.substring(0, jLabel.length - 2)] === undefined) {
          q[jLabel.substring(0, jLabel.length - 2)] = {} as Rot3Angles
        }
        (q[jLabel.substring(0, jLabel.length - 2)] as Rot3Angles).y = vec[i]
      }
      else if (jLabel.endsWith('/z')) {
        if (q[jLabel.substring(0, jLabel.length - 2)] === undefined) {
          q[jLabel.substring(0, jLabel.length - 2)] = {} as Rot3Angles
        }
        (q[jLabel.substring(0, jLabel.length - 2)] as Rot3Angles).z = vec[i]
      }
      else {
        q[jLabel] = vec[i]
      }
    }
    return q
  }

  getCurrentStateVector() {
    return this.configToVector(this.getCurrentStateConfig())
  }

  getCurrentStateConfig() {
    const q: JointAngles = {}
    for (const name in this.map) {
      if (name.startsWith('RJoint_')) {
        const child = this.map[name]
        if (child.rotation && child.rotation.isEuler) {
          if (name.includes('_XYZ_')) {
            q[name] = {
              x: child.rotation.x,
              y: child.rotation.y,
              z: child.rotation.z,
            }
          }
          else if (name.includes('_Z_')) {
            q[name] = child.rotation.z
          }
        }
      }
    }
    return q
  }

  setConfiguration(q: JointAngles) {
    for (const joint in q) {
      const child = this.map[joint]
      const qv = q[joint]

      if (isDictionary(qv)) {
        const qc = qv as Rot3Angles
        // const qh = this.homePositionConfig[joint] as Rot3Angles
        // child.rotation.set( qh["x"] - qc["x"], qh["y"] - qc["y"], qh["z"] - qc["z"], "XYZ");
        child.rotation.set(qc.x, qc.y, qc.z, 'XYZ')
      }
      else {
        // const qh = this.homePositionConfig[joint] as number
        // child.rotation.set( child.rotation.x, child.rotation.y, qh - qc, "XYZ");
        if (!this.yup) {
          child.rotation.set(
            child.rotation.x,
            child.rotation.y,
            qv as number,
            'XYZ',
          )
        }
        else {
          child.rotation.set(
            child.rotation.x,
            qv as number,
            child.rotation.z,
            'XYZ',
          )
        }
      }
      child.updateMatrixWorld(true)
    }
  }
}

export { Kinematics }
export type { JointAngles }
export type { LinkTransformations, Rot3Angles }
