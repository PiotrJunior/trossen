// The pose pipeline as the app computed it up to protocol v6.
//
// No longer shipped in the app: under v6 the phone sends a raw camera reading
// and the host does this arithmetic, in the teleoperator package's
// transforms.py. Kept here, still compiling, so the reference fixture that
// pins that port's behaviour can still be regenerated -- a frozen CSV nobody
// can reproduce is a much weaker check than one anybody can.
//
// Changing this file changes the specification. That is almost never what you
// want: the app no longer runs it, so a change here only moves the goalposts
// the Python is measured against.

import Foundation
import simd

/// Rotation part of a 4x4, as a 3x3.
nonisolated func rot(_ m: simd_float4x4) -> simd_float3x3 {
    simd_float3x3(SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
                  SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
                  SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z))
}

/// ARKit axis convention -> the robot's.
///
/// Equivalent to conjugation by the single fixed matrix
/// `P = [[0,0,-1],[-1,0,0],[0,1,0]]`: `P @ v` for the translation and
/// `P @ M @ P^T` for the rotation, since a rotation is an operator rather than
/// a vector. Checked against this implementation over 2000 random rotations
/// with exactly zero difference. Written out longhand here because that is how
/// it has always been; the Python port uses the `P` form, which is far harder
/// to get subtly wrong.
nonisolated func arkitToROSPose(_ m: simd_float4x4) -> Pose {
    let tx = -m.columns.3.z
    let ty = -m.columns.3.x
    let tz =  m.columns.3.y

    let r = simd_float3x3(
        SIMD3( m.columns.2.z,  m.columns.2.x, -m.columns.2.y),
        SIMD3( m.columns.0.z,  m.columns.0.x, -m.columns.0.y),
        SIMD3(-m.columns.1.z, -m.columns.1.x,  m.columns.1.y)
    )
    let q = simd_quatf(r)
    return Pose(tx: tx, ty: ty, tz: tz,
                qx: q.vector.x, qy: q.vector.y, qz: q.vector.z, qw: q.vector.w)
}

/// The phone's motion since the Sync press, expressed the way the robot wants
/// it: scaled, in the calibration basis, in the robot's axis convention.
///
/// - `transform`:  the current ARKit camera pose
/// - `leaderHome`: the ARKit camera pose frozen when Sync was pressed
/// - `robotHome`:  the pose captured by "Set Robot Home". Only its ROTATION is
///                 used; the translation is discarded.
nonisolated func leaderMotion(
    transform: simd_float4x4,
    leaderHome: simd_float4x4,
    robotHome: simd_float4x4,
    translation: AxisScale,
    rotation: AxisScale
) -> Pose {
    let dp = transform.columns.3 - leaderHome.columns.3
    let dR = rot(transform) * rot(leaderHome).inverse
    let R_rh = rot(robotHome)
    let R_rel = R_rh.inverse * dR * R_rh
    let p_rel = R_rh.inverse * SIMD3<Float>(dp.x, dp.y, dp.z)

    let sp = translation.apply(p_rel)
    let q = simd_quatf(R_rel)
    // `axis` is imag/|imag|, so an exactly-identity rotation gives 0/0 = NaN,
    // and NaN * 0 stays NaN rather than collapsing to no rotation. That NaN
    // then survives the `mag < 1e-6` guard below (every comparison against NaN
    // is false) and goes on the wire as the commanded orientation.
    //
    // Reachable whenever ARKit hands us a frame whose rotation exactly equals
    // the one frozen at the Sync press -- repeated transforms during
    // relocalisation or `.limited` tracking, not hand-steadiness.
    let angle = q.angle
    let scaledOmega = rotation.apply(angle < 1e-6 ? SIMD3<Float>.zero : q.axis * angle)
    let mag = simd_length(scaledOmega)
    let scaledQ: simd_quatf = (mag < 1e-6)
        ? simd_quatf(ix: 0, iy: 0, iz: 0, r: 1)
        : simd_quatf(angle: mag, axis: scaledOmega / mag)
    var target = simd_float4x4(scaledQ)
    target.columns.3 = SIMD4(sp.x, sp.y, sp.z, 1)
    return arkitToROSPose(target)
}
