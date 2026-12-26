///|
fn near(
  actual : Double,
  expected : Double,
  epsilon~ : Double = 1.0e-8,
) -> Unit raise {
  assert_true((actual - expected).abs() < epsilon)
}

///|
test "TUM parse with comments and quaternion normalization" {
  let a = @moontraj.parse_tum("# sample\r\n\n0\t1 2 3 0 0 0 -2 # note\r\n")
  assert_eq(a.length(), 1)
  assert_eq(a[0].timestamp(), 0.0)
  assert_eq(a[0].translation(), (1.0, 2.0, 3.0))
  assert_eq(a[0].quaternion(), (0.0, 0.0, 0.0, -1.0))
}

///|
test "known translation and rotation errors" {
  let a = @moontraj.parse_tum("0 0 0 0 0 0 0 1\n1 1 0 0 0 0 0 1")
  let b = @moontraj.parse_tum("0 3 4 0 0 0 1 1\n1 1 0 0 0 0 0 -1")
  let report = @moontraj.evaluate_absolute(a, b)
  assert_eq(report.matched_count, 2)
  near(report.translation_error_m.mean, 2.5)
  near(report.translation_error_m.rmse, 12.5.sqrt())
  near(report.rotation_error_deg.mean, 45.0)
  near(report.rotation_error_deg.max, 90.0)
}

///|
test "time association offset coverage and no reuse" {
  let a = @moontraj.parse_tum(
    "0 0 0 0 0 0 0 1\n1 0 0 0 0 0 0 1\n2 0 0 0 0 0 0 1",
  )
  let b = @moontraj.parse_tum("0.1 0 0 0 0 0 0 1\n2.1 0 0 0 0 0 0 1")
  let matches = @moontraj.associate(a, b, 0.01, -0.1)
  assert_eq(matches.length(), 2)
  assert_eq(matches[1].reference_index, 2)
  let report = @moontraj.evaluate_absolute(
    a,
    b,
    tolerance_s=0.01,
    offset_s=-0.1,
  )
  near(report.coverage_reference, 2.0 / 3.0)
  near(report.coverage_estimate, 1.0)
}

///|
test "strict parse rejects malformed rows" {
  let bad = [
    "1 0 0 0 0 0 0", "1 0 0 0 0 0 0 0", "1 nan 0 0 0 0 0 1", "1 inf 0 0 0 0 0 1",
    "1 abc 0 0 0 0 0 1", "1 0 0 0 0 0 0 1\n1 0 0 0 0 0 0 1",
  ]
  for source in bad {
    let rejected = try {
      let _ = @moontraj.parse_tum(source)
      false
    } catch {
      InvalidRow(_, _) => true
      _ => false
    }
    assert_true(rejected)
  }
}

///|
test "no matches is explicit error" {
  let a = @moontraj.parse_tum("0 0 0 0 0 0 0 1")
  let b = @moontraj.parse_tum("1 0 0 0 0 0 0 1")
  let rejected = try {
    let _ = @moontraj.evaluate_absolute(a, b)
    false
  } catch {
    NoMatches => true
    _ => false
  }
  assert_true(rejected)
}
