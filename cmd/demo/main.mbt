///|
fn main {
  let reference = @moontraj.parse_tum(
    "0 0 0 0 0 0 0 1\n1 1 0 0 0 0 0 1\n2 2 0 0 0 0 0 1",
  ) catch {
    _ => abort("unexpected synthetic reference parse error")
  }
  let estimate = @moontraj.parse_tum(
    "0.1 0 0 0 0 0 0 1\n2.1 2.2 0 0 0 0 0.1 0.995",
  ) catch {
    _ => abort("unexpected synthetic estimate parse error")
  }
  let report = @moontraj.evaluate_absolute(
    reference,
    estimate,
    tolerance_s=0.01,
    offset_s=-0.1,
  ) catch {
    _ => abort("unexpected synthetic evaluation error")
  }
  println(report.to_json().stringify())
}
