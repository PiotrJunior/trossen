import Foundation
import simd

/// The pose math that turns ARKit frames into what goes on the wire.
///
/// Deliberately free of ARKit, SwiftUI, Network and MessagePack imports: the
/// only dependency is `simd`. That is what lets `tools/golden/` compile THIS
/// FILE -- not a transcription of it -- into a command-line harness and dump
/// reference vectors for the Python port to reproduce.
///
/// Do not add an import here without checking that harness still builds.

/// One pose in the robot's axis convention, as it appears on the wire.
struct Pose: Sendable {
    let tx, ty, tz: Float
    let qx, qy, qz, qw: Float
}

/// Per-axis gain applied to the phone's motion before it goes on the wire.
/// `unified` scales all three axes by `uniform`; otherwise each axis takes its
/// own factor.
///
/// The stored factors are named for the *output* (ROS) axes, while the vectors
/// they scale are still in the ARKit robot-home basis -- hence the rotation in
/// `apply`. arkitToROSPose maps ARKit (+Y, ±X, ±Z) -> (Z, Y, X), so ROS X is
/// ARKit z, ROS Y is ARKit x, ROS Z is ARKit y.
nonisolated struct AxisScale: Sendable {
    let unified: Bool
    let uniform: Float
    let x, y, z: Float

    func apply(_ v: SIMD3<Float>) -> SIMD3<Float> {
        if unified { return v * uniform }
        return SIMD3<Float>(v.x * y, v.y * z, v.z * x)
    }
}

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
