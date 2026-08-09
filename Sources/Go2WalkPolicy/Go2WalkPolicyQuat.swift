/// A minimal quaternion rotation helper, deliberately NOT imported from the
/// `MuJoCo` module — this file must build for the robot's own companion
/// computer, which has no MuJoCo/CMuJoCo installation.
///
/// Rotates `v` by the conjugate (inverse, for a unit quaternion) of
/// `orientation` — i.e. expresses a world-frame vector in the frame
/// `orientation` describes. Standard quaternion vector-rotation identity
/// `v' = v + 2w(q_v x v) + 2(q_v x (q_v x v))`, applied with `q_v` negated
/// (the conjugate) since we want the inverse rotation.
///
/// - Parameter orientation: `(w, x, y, z)`, matching `IMUReading.orientation`.
public func projectIntoBodyFrame(
    _ v: (Double, Double, Double), orientation: (Double, Double, Double, Double)
) -> (Double, Double, Double) {
    let (w, x, y, z) = orientation
    // Conjugate: negate the vector part.
    let qv = (-x, -y, -z)
    let t = cross(qv, v)
    let t2 = (2 * t.0, 2 * t.1, 2 * t.2)
    let c2 = cross(qv, t2)
    return (v.0 + w * t2.0 + c2.0, v.1 + w * t2.1 + c2.1, v.2 + w * t2.2 + c2.2)
}

private func cross(
    _ a: (Double, Double, Double), _ b: (Double, Double, Double)
) -> (Double, Double, Double) {
    (a.1 * b.2 - a.2 * b.1, a.2 * b.0 - a.0 * b.2, a.0 * b.1 - a.1 * b.0)
}

/// `(0, 0, -1)` (world gravity direction) rotated into the body frame
/// described by `orientation` — the observation's `projected_gravity` term.
public func projectedGravity(orientation: (Double, Double, Double, Double)) -> (Double, Double, Double) {
    projectIntoBodyFrame((0, 0, -1), orientation: orientation)
}
