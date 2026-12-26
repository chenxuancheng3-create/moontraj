///|
/// The translation is in metres; a quaternion is ordered (x,y,z,w).
struct Pose {
  time : Double
  x : Double
  y : Double
  z : Double
  qx : Double
  qy : Double
  qz : Double
  qw : Double
}

///|
#derive(Debug)
pub(all) suberror TrajectoryError {
  InvalidRow(Int32, String)
  InvalidOptions(String)
  NoMatches
  NumericOverflow
}

///|
/// Read an immutable pose's timestamp.
pub fn Pose::timestamp(self : Pose) -> Double {
  self.time
}

///|
pub fn Pose::translation(self : Pose) -> (Double, Double, Double) {
  (self.x, self.y, self.z)
}

///|
pub fn Pose::quaternion(self : Pose) -> (Double, Double, Double, Double) {
  (self.qx, self.qy, self.qz, self.qw)
}

///|
fn finite(x : Double) -> Bool {
  !x.is_nan() && !x.is_inf()
}

///|
fn max_double(a : Double, b : Double) -> Double {
  if a > b {
    a
  } else {
    b
  }
}

///|
fn norm3(x : Double, y : Double, z : Double) -> Double {
  let s = max_double(max_double(x.abs(), y.abs()), z.abs())
  if s == 0.0 {
    0.0
  } else {
    let a = x / s
    let b = y / s
    let c = z / s
    s * (a * a + b * b + c * c).sqrt()
  }
}

///|
/// Parses the public TUM RGB-D eight-column text format. Blank lines and
/// comments beginning with # are ignored. Comments after a record are legal.
/// Tokens are split on ASCII spaces/tabs/CR. Quaternions are normalized using
/// a scale to avoid overflow/underflow. Input must already be strictly sorted.
pub fn parse_tum(source : String) -> Array[Pose] raise TrajectoryError {
  let poses : Array[Pose] = []
  let mut line_num = 0
  for line in source.split("\n") {
    line_num += 1
    let tokens : Array[String] = []
    let mut token = StringBuilder()
    let mut token_length = 0
    for ch in line {
      if ch == '#' {
        break
      }
      if ch == ' ' || ch == '\t' || ch == '\r' {
        if token_length != 0 {
          tokens.push(token.to_string())
          token = StringBuilder()
          token_length = 0
        }
      } else {
        token.write_char(ch)
        token_length += 1
      }
    }
    if token_length != 0 {
      tokens.push(token.to_string())
    }
    if tokens.length() == 0 {
      continue
    }
    if tokens.length() != 8 {
      raise InvalidRow(line_num, "expected exactly 8 numeric columns")
    }
    let values : Array[Double] = []
    for token in tokens {
      let value = @string.parse_double(token[:]) catch {
        _ => raise InvalidRow(line_num, "invalid number: " + token)
      }
      if !finite(value) {
        raise InvalidRow(line_num, "non-finite number")
      }
      values.push(value)
    }
    let time = values[0]
    if poses.length() > 0 && !(time > poses[poses.length() - 1].time) {
      raise InvalidRow(line_num, "timestamps must be strictly increasing")
    }
    let s = max_double(
      max_double(values[4].abs(), values[5].abs()),
      max_double(values[6].abs(), values[7].abs()),
    )
    if s == 0.0 {
      raise InvalidRow(line_num, "zero quaternion")
    }
    let qx = values[4] / s
    let qy = values[5] / s
    let qz = values[6] / s
    let qw = values[7] / s
    let n = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt()
    poses.push({
      time,
      x: values[1],
      y: values[2],
      z: values[3],
      qx: qx / n,
      qy: qy / n,
      qz: qz / n,
      qw: qw / n,
    })
  }
  poses
}

///|
#derive(Debug)
pub(all) struct Match {
  reference_index : Int32
  estimate_index : Int32
  time_error_s : Double
}

///|
/// Maximum-cardinality ordered pairing for monotonic timestamps.
/// Greedily pairs the earliest feasible timestamps within tolerance.
/// Estimate timestamps are shifted by offset_s; never reuses a sample.
/// Does not minimize the sum of absolute time differences.
pub fn associate(
  reference : Array[Pose],
  estimate : Array[Pose],
  tolerance_s : Double,
  offset_s : Double,
) -> Array[Match] raise TrajectoryError {
  if !finite(tolerance_s) || tolerance_s < 0.0 || !finite(offset_s) {
    raise InvalidOptions(
      "tolerance must be finite and nonnegative; offset must be finite",
    )
  }
  // Callers may reorder a parsed array, so verify these too.
  for i in 1..<reference.length() {
    if !(reference[i].time > reference[i - 1].time) {
      raise InvalidOptions("reference timestamps not strictly increasing")
    }
  }
  for i in 1..<estimate.length() {
    if !(estimate[i].time > estimate[i - 1].time) {
      raise InvalidOptions("estimate timestamps not strictly increasing")
    }
  }
  let result : Array[Match] = []
  let mut i = 0
  let mut j = 0
  while i < reference.length() && j < estimate.length() {
    let shifted = estimate[j].time + offset_s
    let diff = shifted - reference[i].time
    if !finite(shifted) || !finite(diff) {
      raise NumericOverflow
    }
    if diff.abs() <= tolerance_s {
      result.push({ reference_index: i, estimate_index: j, time_error_s: diff, })
      i += 1
      j += 1
    } else if diff < 0.0 {
      j += 1
    } else {
      i += 1
    }
  }
  result
}
