//! Designs may store wiring harness netlist metadata (`harness_netlist`) and timeline
//! features `harness_port`, `harness_clip`, and `harness_route` for parametric 3D cable harness
//! routing. Older designs have an empty netlist and no harness features. The last release opens
//! a newer design with a warning and preserves what it cannot read (see `crate::newer_file`).
