///|
#derive(Debug)
pub(all) struct Stats {
  count : Int32
  mean : Double
  rmse : Double
  median : Double
  max : Double
}

///|
#derive(Debug)
pub(all) struct Report {
  reference_count : Int32
  estimate_count : Int32
  matched_count : Int32
  coverage_reference : Double
  coverage_estimate : Double
  time_error_s : Stats
  translation_error_m : Stats
  rotation_error_deg : Stats
}

///|
fn summarize(errors : Array[Double]) -> Stats raise TrajectoryError {
  if errors.length() == 0 {
    raise NoMatches
  }
  let sorted = errors.copy()
  sorted.sort()
  let count = sorted.length()
  let n = count.to_double()
  let maximum = sorted[count - 1]
  if !finite(maximum) {
    raise NumericOverflow
  }
  // Scaling prevents overflow in the sum of squared errors.
  let mut sum = 0.0
  let mut sum2 = 0.0
  if maximum > 0.0 {
    for e in sorted {
      let v = e / maximum
      sum += v
      sum2 += v * v
    }
  }
  let median = if count % 2 == 1 {
    sorted[count / 2]
  } else {
    sorted[count / 2 - 1] / 2.0 + sorted[count / 2] / 2.0
  }
  {
    count,
    mean: maximum * (sum / n),
    rmse: maximum * (sum2 / n).sqrt(),
    median,
    max: maximum,
  }
}

///|
/// Rotation angle of q_ref^-1 * q_est, computed with atan2 to retain
/// precision for nearly identical orientations and sign-invariant quaternions.
fn rotation_error(a : Pose, b : Pose) -> Double {
  let x = a.qw * b.qx - a.qx * b.qw - a.qy * b.qz + a.qz * b.qy
  let y = a.qw * b.qy + a.qx * b.qz - a.qy * b.qw - a.qz * b.qx
  let z = a.qw * b.qz - a.qx * b.qy + a.qy * b.qx - a.qz * b.qw
  let w = a.qw * b.qw + a.qx * b.qx + a.qy * b.qy + a.qz * b.qz
  2.0 * @math.atan2(norm3(x, y, z), w.abs()) * 180.0 / 3.141592653589793
}

///|
/// The absolute error assumes poses share the same world frame and scale.
/// It is intentionally not aligned ATE. An unmatched input returns NoMatches.
pub fn evaluate_absolute(
  reference : Array[Pose],
  estimate : Array[Pose],
  tolerance_s~ : Double = 0.02,
  offset_s~ : Double = 0.0,
) -> Report raise TrajectoryError {
  let matches = associate(reference, estimate, tolerance_s, offset_s)
  if matches.length() == 0 {
    raise NoMatches
  }
  let t : Array[Double] = []
  let r : Array[Double] = []
  let dt : Array[Double] = []
  for m in matches {
    let a = reference[m.reference_index]
    let b = estimate[m.estimate_index]
    let e = norm3(b.x - a.x, b.y - a.y, b.z - a.z)
    let angle = rotation_error(a, b)
    if !finite(e) || !finite(angle) {
      raise NumericOverflow
    }
    t.push(e)
    r.push(angle)
    dt.push(m.time_error_s.abs())
  }
  {
    reference_count: reference.length(),
    estimate_count: estimate.length(),
    matched_count: matches.length(),
    coverage_reference: matches.length().to_double() /
    reference.length().to_double(),
    coverage_estimate: matches.length().to_double() /
    estimate.length().to_double(),
    time_error_s: summarize(dt),
    translation_error_m: summarize(t),
    rotation_error_deg: summarize(r),
  }
}

///|
pub fn Stats::to_json(self : Stats) -> Json {
  {
    "count": @json.to_json(self.count),
    "mean": @json.to_json(self.mean),
    "rmse": @json.to_json(self.rmse),
    "median": @json.to_json(self.median),
    "max": @json.to_json(self.max),
  }
}

///|
pub fn Report::to_json(self : Report) -> Json {
  {
    "reference_count": @json.to_json(self.reference_count),
    "estimate_count": @json.to_json(self.estimate_count),
    "matched_count": @json.to_json(self.matched_count),
    "coverage_reference": @json.to_json(self.coverage_reference),
    "coverage_estimate": @json.to_json(self.coverage_estimate),
    "time_error_s": self.time_error_s.to_json(),
    "translation_error_m": self.translation_error_m.to_json(),
    "rotation_error_deg": self.rotation_error_deg.to_json(),
    "alignment": @json.to_json("none (same world frame and scale required)"),
  }
}
