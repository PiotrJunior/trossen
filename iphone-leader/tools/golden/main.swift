// Emits reference vectors for the Python port of the iLeader pose math.
//
// Compiled together with ../../iLeader/LeaderMath.swift -- the app's actual
// source, not a copy -- so whatever this prints is by construction what the
// app computes. See tools/golden/run.sh.
//
// Inputs are expressed the way protocol v6 puts them on the wire (position +
// quaternion, plus the home rotation), so the fixture doubles as a
// specification of that message.

import Foundation
import simd

// Deterministic and self-contained: the Python side only reads the CSV, so
// this never has to match any other generator.
struct LCG {
    var state: UInt64
    mutating func next() -> Float {
        state = state &* 6364136223846793005 &+ 1442695040888963407
        return Float(Double(state >> 11) / Double(1 << 53))  // [0, 1)
    }
    mutating func symmetric(_ scale: Float) -> Float { (next() * 2 - 1) * scale }
    mutating func axis() -> SIMD3<Float> {
        var v = SIMD3<Float>(symmetric(1), symmetric(1), symmetric(1))
        while simd_length(v) < 1e-3 {
            v = SIMD3<Float>(symmetric(1), symmetric(1), symmetric(1))
        }
        return simd_normalize(v)
    }
}

func matrix(position p: SIMD3<Float>, quaternion q: simd_quatf) -> simd_float4x4 {
    var m = simd_float4x4(q)
    m.columns.3 = SIMD4<Float>(p.x, p.y, p.z, 1)
    return m
}

struct Case {
    let name: String
    let curPos: SIMD3<Float>
    let curQuat: simd_quatf
    let homePos: SIMD3<Float>
    let homeQuat: simd_quatf
    let calibQuat: simd_quatf
    let tScale: AxisScale
    let rScale: AxisScale
}

let unit = AxisScale(unified: true, uniform: 1, x: 1, y: 1, z: 1)
let identityQ = simd_quatf(ix: 0, iy: 0, iz: 0, r: 1)

var cases: [Case] = []

func add(_ name: String,
         curPos: SIMD3<Float> = .zero, curQuat: simd_quatf = identityQ,
         homePos: SIMD3<Float> = .zero, homeQuat: simd_quatf = identityQ,
         calibQuat: simd_quatf = identityQ,
         tScale: AxisScale = unit, rScale: AxisScale = unit) {
    cases.append(Case(name: name, curPos: curPos, curQuat: curQuat,
                      homePos: homePos, homeQuat: homeQuat, calibQuat: calibQuat,
                      tScale: tScale, rScale: rScale))
}

// 1. Degenerate: no motion at all. simd_quatf(identity).axis is 0/0, so this
//    is the case most likely to differ between implementations.
add("identity")

// 2. Pure translation along each ARKit axis, both directions.
for (i, name) in ["x", "y", "z"].enumerated() {
    for sign: Float in [1, -1] {
        var p = SIMD3<Float>.zero
        p[i] = 0.25 * sign
        add("translate_\(name)_\(sign > 0 ? "pos" : "neg")", curPos: p)
    }
}

// 3. Pure rotation about each ARKit axis, including close to a half turn where
//    the axis-from-quaternion extraction is worst conditioned.
for (i, name) in ["x", "y", "z"].enumerated() {
    for angle: Float in [0.1, 0.75, 1.5707963, 3.0, 3.1415, -0.75] {
        var ax = SIMD3<Float>.zero
        ax[i] = 1
        add("rotate_\(name)_\(angle)", curQuat: simd_quatf(angle: angle, axis: ax))
    }
}

// 4. Calibration rotated away from identity: exercises the conjugation, which
//    is invisible whenever the calibration is identity.
for angle: Float in [0.5, 1.5707963, 2.5] {
    add("calib_yaw_\(angle)",
        curPos: SIMD3<Float>(0.1, 0.2, -0.3),
        curQuat: simd_quatf(angle: 0.4, axis: simd_normalize(SIMD3<Float>(1, 2, 3))),
        calibQuat: simd_quatf(angle: angle, axis: SIMD3<Float>(0, 1, 0)))
}

// 5. Non-identity leader home, so dp and dR are both non-trivial.
add("home_offset",
    curPos: SIMD3<Float>(0.4, -0.2, 0.1),
    curQuat: simd_quatf(angle: 0.9, axis: simd_normalize(SIMD3<Float>(-1, 0.5, 2))),
    homePos: SIMD3<Float>(0.1, 0.1, 0.1),
    homeQuat: simd_quatf(angle: 0.3, axis: simd_normalize(SIMD3<Float>(0, 1, 1))),
    calibQuat: simd_quatf(angle: 1.1, axis: SIMD3<Float>(0, 1, 0)))

// 6. Gains, unified and per-axis. The per-axis permutation is the thing most
//    likely to be transcribed wrongly.
add("scale_unified_half",
    curPos: SIMD3<Float>(0.3, 0.2, 0.1),
    curQuat: simd_quatf(angle: 0.8, axis: simd_normalize(SIMD3<Float>(1, 1, 0))),
    tScale: AxisScale(unified: true, uniform: 0.5, x: 9, y: 9, z: 9),
    rScale: AxisScale(unified: true, uniform: 0.25, x: 9, y: 9, z: 9))
add("scale_per_axis",
    curPos: SIMD3<Float>(0.3, 0.2, 0.1),
    curQuat: simd_quatf(angle: 0.8, axis: simd_normalize(SIMD3<Float>(1, 1, 0))),
    tScale: AxisScale(unified: false, uniform: 9, x: 0.2, y: 0.5, z: 1.5),
    rScale: AxisScale(unified: false, uniform: 9, x: 1.25, y: 0.4, z: 0.75))

// 7. Bulk random coverage.
var rng = LCG(state: 0x5EED_1234_ABCD_0001)
for i in 0..<400 {
    add("random_\(i)",
        curPos: SIMD3<Float>(rng.symmetric(0.6), rng.symmetric(0.6), rng.symmetric(0.6)),
        curQuat: simd_quatf(angle: rng.symmetric(3.1), axis: rng.axis()),
        homePos: SIMD3<Float>(rng.symmetric(0.3), rng.symmetric(0.3), rng.symmetric(0.3)),
        homeQuat: simd_quatf(angle: rng.symmetric(3.1), axis: rng.axis()),
        calibQuat: simd_quatf(angle: rng.symmetric(3.1), axis: rng.axis()),
        tScale: AxisScale(unified: false, uniform: 9,
                          x: 0.2 + rng.next() * 2, y: 0.2 + rng.next() * 2, z: 0.2 + rng.next() * 2),
        rScale: AxisScale(unified: false, uniform: 9,
                          x: 0.2 + rng.next() * 2, y: 0.2 + rng.next() * 2, z: 0.2 + rng.next() * 2))
}

func f(_ v: Float) -> String { String(format: "%.9g", v) }

// Assert what the wire format assumes: the calibration TRANSLATION is unused.
// If this ever fires, v6 is dropping information it needs.
var translationIndependent = true
for c in cases.prefix(50) {
    let a = leaderMotion(transform: matrix(position: c.curPos, quaternion: c.curQuat),
                         leaderHome: matrix(position: c.homePos, quaternion: c.homeQuat),
                         robotHome: matrix(position: .zero, quaternion: c.calibQuat),
                         translation: c.tScale, rotation: c.rScale)
    let b = leaderMotion(transform: matrix(position: c.curPos, quaternion: c.curQuat),
                         leaderHome: matrix(position: c.homePos, quaternion: c.homeQuat),
                         robotHome: matrix(position: SIMD3<Float>(3, -7, 11), quaternion: c.calibQuat),
                         translation: c.tScale, rotation: c.rScale)
    // NaN-aware: a plain != reports every NaN pair as different, which would
    // turn an output bug into a false "translation is used" result.
    func same(_ x: Float, _ y: Float) -> Bool { x == y || (x.isNaN && y.isNaN) }
    if !same(a.tx, b.tx) || !same(a.ty, b.ty) || !same(a.tz, b.tz)
        || !same(a.qx, b.qx) || !same(a.qy, b.qy) || !same(a.qz, b.qz) || !same(a.qw, b.qw) {
        translationIndependent = false
    }
}
FileHandle.standardError.write(
    "calibration translation unused: \(translationIndependent)\n".data(using: .utf8)!)
if !translationIndependent { exit(1) }

// No output may be non-finite: a NaN here reaches the arm as a commanded pose.
var nonFinite: [String] = []
for c in cases {
    let o = leaderMotion(transform: matrix(position: c.curPos, quaternion: c.curQuat),
                         leaderHome: matrix(position: c.homePos, quaternion: c.homeQuat),
                         robotHome: matrix(position: .zero, quaternion: c.calibQuat),
                         translation: c.tScale, rotation: c.rScale)
    for v in [o.tx, o.ty, o.tz, o.qx, o.qy, o.qz, o.qw] where !v.isFinite {
        nonFinite.append(c.name)
        break
    }
}
FileHandle.standardError.write(
    "non-finite outputs: \(nonFinite.count)\(nonFinite.isEmpty ? "" : " -> \(nonFinite)")\n"
        .data(using: .utf8)!)
if !nonFinite.isEmpty { exit(1) }

print([
    "name",
    "cur_px", "cur_py", "cur_pz", "cur_qx", "cur_qy", "cur_qz", "cur_qw",
    "home_px", "home_py", "home_pz", "home_qx", "home_qy", "home_qz", "home_qw",
    "calib_qx", "calib_qy", "calib_qz", "calib_qw",
    "ts_unified", "ts_uniform", "ts_x", "ts_y", "ts_z",
    "rs_unified", "rs_uniform", "rs_x", "rs_y", "rs_z",
    "out_tx", "out_ty", "out_tz", "out_qx", "out_qy", "out_qz", "out_qw",
].joined(separator: ","))

for c in cases {
    let out = leaderMotion(
        transform: matrix(position: c.curPos, quaternion: c.curQuat),
        leaderHome: matrix(position: c.homePos, quaternion: c.homeQuat),
        robotHome: matrix(position: .zero, quaternion: c.calibQuat),
        translation: c.tScale,
        rotation: c.rScale
    )
    print([
        c.name,
        f(c.curPos.x), f(c.curPos.y), f(c.curPos.z),
        f(c.curQuat.vector.x), f(c.curQuat.vector.y), f(c.curQuat.vector.z), f(c.curQuat.vector.w),
        f(c.homePos.x), f(c.homePos.y), f(c.homePos.z),
        f(c.homeQuat.vector.x), f(c.homeQuat.vector.y), f(c.homeQuat.vector.z), f(c.homeQuat.vector.w),
        f(c.calibQuat.vector.x), f(c.calibQuat.vector.y), f(c.calibQuat.vector.z), f(c.calibQuat.vector.w),
        c.tScale.unified ? "1" : "0", f(c.tScale.uniform), f(c.tScale.x), f(c.tScale.y), f(c.tScale.z),
        c.rScale.unified ? "1" : "0", f(c.rScale.uniform), f(c.rScale.x), f(c.rScale.y), f(c.rScale.z),
        f(out.tx), f(out.ty), f(out.tz), f(out.qx), f(out.qy), f(out.qz), f(out.qw),
    ].joined(separator: ","))
}
