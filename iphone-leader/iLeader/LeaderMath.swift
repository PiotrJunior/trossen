import Foundation
import simd

/// Wire-facing value types.
///
/// Deliberately free of ARKit, SwiftUI, Network and MessagePack imports: the
/// only dependency is `simd`, so `tools/golden/` can compile this alongside
/// `reference.swift` to regenerate the fixture pinning the Python port.
///
/// The pose pipeline that used to live here moved to `tools/golden/
/// reference.swift` when protocol v6 made the host responsible for it.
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
nonisolated func rotationOnly(_ m: simd_float4x4) -> simd_float3x3 {
    simd_float3x3(SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
                  SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
                  SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z))
}

extension AxisScale {
    /// The three gains as sent on the wire.
    ///
    /// Resolving the unified toggle here means the host receives three numbers
    /// per channel and never has to know a UI mode exists.
    var resolved: SIMD3<Float> {
        unified ? SIMD3(uniform, uniform, uniform) : SIMD3(x, y, z)
    }
}

/// One outbound motion frame, protocol v6.
///
/// The pose is a RAW ARKit camera reading. Up to v5 this carried motion the
/// phone had already computed -- delta since the Sync press, rotated into the
/// calibration basis, scaled, converted to robot axes. All of that is now the
/// host's job.
nonisolated struct MotionFrame: Sendable {
    let cameraPosition: SIMD3<Float>
    let cameraOrientation: simd_quatf
    /// "Set Robot Home". ROTATION ONLY -- the translation was never used, and
    /// the golden harness asserts it.
    ///
    /// Sent every frame rather than as a one-off event: under lerobot-record
    /// the host process is recreated for every session while this app runs for
    /// hours, so a host-owned calibration would be lost on each restart.
    let calibration: simd_quatf
    let homeValid: Bool
    let sync: Bool
    let toolValue: Float
    let recording: Bool
    let discard: Bool
    let freeDrive: Bool
    let success: Bool
    let fail: Bool
    let translationGains: SIMD3<Float>
    let rotationGains: SIMD3<Float>
    let srcTimestamp: Double
}
