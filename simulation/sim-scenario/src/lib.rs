// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure-Rust leaf crate for declarative `simulation_test` parsing, capability matching,
//! deterministic tick-grid sampling, push retry scheduling, and arena return steering.
//!
//! Strictly MuJoCo-free, ORT-free, and `#![forbid(unsafe_code)]`.

#![forbid(unsafe_code)]

pub mod rng;
pub mod sampling;
pub mod spec;

pub use rng::Rng64;
pub use sampling::{
    ARENA_RETURN_GAIN, ARENA_RETURN_MARGIN_M, ARENA_RETURN_SPAN_FRACTION, YAW_RATE_CHANNEL_IDS,
    apply_arena_return_steering, apply_arena_return_steering_ticks, find_yaw_rate_channel_index,
    is_push_retry_due, sample_channel_ticks, sec_to_ticks, snap_ticks_to_grid,
};
pub use spec::{
    CapabilityChannel, ContinuousCapability, DEFAULT_MAX_PUSH_ATTEMPTS, DEFAULT_MAX_PUSH_FORCE_N,
    DEFAULT_MAX_SPEED_FRACTION, DEFAULT_MIN_SPEED_FRACTION, DEFAULT_OBSERVE_SETTLED_S,
    DEFAULT_OBSERVE_TIMEOUT_S, DEFAULT_PRIMARY_POSITIVE_BIAS, DEFAULT_PROTECT_WINDOW_S,
    DEFAULT_RETRY_AFTER_S, DEFAULT_RETRY_SCALE, DEFAULT_SECONDARY_CHANNEL_SCALE,
    DEFAULT_TERTIARY_CHANNEL_SCALE, DEFAULT_WARMUP_S, SceneTestCatalog, SimTestScenario,
    SimTestSpec, SimTestStatus, match_scenario_capabilities, parse_scene_test_catalog,
    parse_sim_test_spec, pick_scenario, tilt_rad,
};

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn scenario_validation_grid_snap_and_fail_closed_matching() {
        let ch = CapabilityChannel {
            id: "vx".into(),
            min_ticks: -105,
            max_ticks: 105,
            origin_ticks: 0,
            default_ticks: 20,
            step_ticks: 10,
            scale_exp: -3,
        };
        assert_eq!(snap_ticks_to_grid(104.0, &ch), 100);
        assert_eq!(snap_ticks_to_grid(106.0, &ch), 100);
        assert_eq!(snap_ticks_to_grid(-106.0, &ch), -100);
        assert_eq!(snap_ticks_to_grid(24.0, &ch), 20);
        assert_eq!(snap_ticks_to_grid(26.0, &ch), 30);

        let bad_force = json!({
            "episode": { "observe_settled_s": 0.5, "observe_timeout_s": 0.8, "auto_reset": true },
            "scenarios": [{
                "kind": "stand_disturbance",
                "weight": 1.0,
                "delay_s": [0.1, 0.2],
                "duration_s": [0.05, 0.1],
                "impulse_weight_ratio": [2.0, 4.0],
                "retry_delay_s": [0.1, 0.2],
                "max_force_n": 0.0
            }]
        });
        assert!(parse_sim_test_spec(&bad_force).is_err());

        let bad_delay = json!({
            "episode": { "observe_settled_s": 0.5, "observe_timeout_s": 0.8, "auto_reset": true },
            "scenarios": [{
                "kind": "stand_disturbance",
                "weight": 1.0,
                "delay_s": [-0.1, 0.2],
                "duration_s": [0.05, 0.1],
                "impulse_weight_ratio": [2.0, 4.0],
                "retry_delay_s": [0.1, 0.2],
                "max_force_n": 10.0
            }]
        });
        assert!(parse_sim_test_spec(&bad_delay).is_err());

        let payload = json!({
            "robot_mass_kg": 4.2,
            "continuous_capabilities": [{
                "skill_id": "walk_a",
                "completion_kind": "continuous",
                "channels": [{
                    "id": "vx",
                    "min_ticks": -100,
                    "max_ticks": 100,
                    "origin_ticks": 0,
                    "default_ticks": 10,
                    "step_ticks": 10,
                    "scale_exp": -3
                }]
            }],
            "simulation_tests": {
                "reflex_a": {
                    "episode": {
                        "observe_settled_s": 0.5,
                        "observe_timeout_s": 0.8,
                        "protect_timeout_s": 1.1,
                        "auto_reset": false
                    },
                    "arming": {},
                    "scenarios": [
                        {
                            "kind": "invalid_zero_force",
                            "weight": 1.0,
                            "delay_s": [0.1, 0.2],
                            "duration_s": [0.01, 0.02],
                            "impulse_weight_ratio": [0.1, 0.2],
                            "retry_delay_s": [0.1, 0.2],
                            "max_force_n": 0.0
                        },
                        {
                            "kind": "capability_locomotion_disturbance",
                            "weight": 1.0,
                            "delay_s": [0.1, 0.2],
                            "duration_s": [0.01, 0.02],
                            "impulse_weight_ratio": [0.1, 0.2],
                            "retry_delay_s": [0.1, 0.2],
                            "warmup_s": 0.05,
                            "max_force_n": 0.5,
                            "requires": {
                                "completion_kind": "continuous",
                                "posture_compatible_with_arming": true
                            }
                        }
                    ]
                }
            }
        });
        let cat = parse_scene_test_catalog(&payload).expect("valid catalog");
        let spec = cat.tests.get("reflex_a").expect("reflex_a spec");
        assert_eq!(spec.scenarios.len(), 1);
        assert!((spec.scenarios[0].max_force_n - 0.5).abs() < 1e-9);
        assert!((spec.scenarios[0].warmup_s - 0.05).abs() < 1e-9);
        assert!((spec.protect_timeout_s - 1.1).abs() < 1e-9);

        let mut rng = Rng64::new(42);
        assert_eq!(
            pick_scenario(spec, &cat.capabilities, &mut rng).unwrap_err(),
            "no_eligible_scenario"
        );
    }

    #[test]
    fn arena_return_steering_and_retry_schedule() {
        assert!(!is_push_retry_due(15, 10, 16, 10));
        assert!(!is_push_retry_due(19, 10, 16, 10));
        assert!(is_push_retry_due(20, 10, 16, 10));
        assert!(is_push_retry_due(22, 10, 22, 5));

        let cmd = [0.25, 0.0, 0.0];
        let ids = ["vx", "vy", "wz"];
        let bounds = [(-0.3, 0.5), (-0.3, 0.3), (-0.6, 0.6)];
        let exps = [-3, -3, -3];
        // Inside arena -> unchanged
        let inside = apply_arena_return_steering(
            &cmd,
            &ids,
            &bounds,
            Some(&exps),
            (1.0, 0.0),
            [1.0, 0.0, 0.0, 0.0],
            2.0,
            ARENA_RETURN_MARGIN_M,
            None,
        );
        assert_eq!(inside[2], 0.0);
        // Far outside +X facing +X -> yaw steering toward origin (pi rad error)
        let outside = apply_arena_return_steering(
            &cmd,
            &ids,
            &bounds,
            Some(&exps),
            (4.0, 0.0),
            [1.0, 0.0, 0.0, 0.0],
            2.0,
            ARENA_RETURN_MARGIN_M,
            None,
        );
        assert!(
            outside[2].abs() > 0.1 && outside[2].abs() <= 0.6 * ARENA_RETURN_SPAN_FRACTION + 1e-3
        );
    }
}
