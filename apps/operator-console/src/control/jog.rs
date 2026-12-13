// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use anyhow::{Context, Result, ensure};
use onboard_robot_control_sdk::{
    BootTime, Command, GimbalCommand, JointPosition, JointWaypoint, Outcome, Request, TeachingMode,
};

pub enum Operation {
    Acquire(String),
    AcquireMulti(Vec<String>),
    AcquireGimbal,
    AcquireTeaching(TeachingMode),
    EnablePlayback,
    Playback(Vec<JointWaypoint>),
    Hold,
    Position(f64),
    Positions(Vec<JointPosition>),
    Gimbal(GimbalCommand),
}

impl Operation {
    pub(super) fn acquires(&self) -> bool {
        matches!(
            self,
            Self::Acquire(_)
                | Self::AcquireMulti(_)
                | Self::AcquireGimbal
                | Self::AcquireTeaching(_)
        )
    }
}

struct Grant {
    id: u64,
    kind: GrantKind,
    until: BootTime,
}

pub(super) enum GrantKind {
    Joints(Vec<String>),
    Gimbal,
    Teaching(TeachingMode),
}

#[derive(Default)]
pub(super) struct Jog {
    grant: Option<Grant>,
    last_number: Option<u64>,
}

impl Jog {
    pub(super) fn request(
        &self,
        number: u64,
        op: Operation,
        confirmed: &Outcome,
    ) -> Result<(Request, Option<GrantKind>)> {
        ensure!(
            self.last_number.is_none_or(|last| number > last),
            "Look up the original operation instead of sending it again"
        );
        match op {
            Operation::Acquire(joint) => {
                return self.acquire_request(number, confirmed, |joint_control, _, _| {
                    let control = joint_control
                        .as_ref()
                        .context("Joint control is unavailable")?;
                    ensure!(
                        control.limits.iter().any(|limit| limit.joint == joint),
                        "The provider did not authorize this joint"
                    );
                    Ok((
                        vec![joint.clone()],
                        &control.grant_until,
                        GrantKind::Joints(vec![joint]),
                    ))
                });
            }
            Operation::AcquireMulti(joints) => {
                return self.acquire_request(number, confirmed, |joint_control, _, _| {
                    let control = joint_control
                        .as_ref()
                        .context("Joint control is unavailable")?;
                    ensure!(!joints.is_empty(), "Select at least one joint");
                    let mut unique = std::collections::BTreeSet::new();
                    for joint in &joints {
                        ensure!(
                            unique.insert(joint.as_str()),
                            "Repeated joint in multi-axis acquisition"
                        );
                        ensure!(
                            control.limits.iter().any(|limit| &limit.joint == joint),
                            "The provider did not authorize joint {joint}"
                        );
                    }
                    Ok((
                        joints.clone(),
                        &control.grant_until,
                        GrantKind::Joints(joints),
                    ))
                });
            }
            Operation::AcquireGimbal => {
                return self.acquire_request(number, confirmed, |_, gimbal_control, _| {
                    let control = gimbal_control
                        .as_ref()
                        .context("Gimbal control is unavailable")?;
                    Ok((
                        vec![control.resource.clone()],
                        &control.grant_until,
                        GrantKind::Gimbal,
                    ))
                });
            }
            Operation::AcquireTeaching(kind) => {
                return self.acquire_request(number, confirmed, |_, _, teaching_control| {
                    let control = teaching_control.context("Teaching control is unavailable")?;
                    ensure!(
                        control.kind == kind,
                        "Robot Control did not confirm the teaching mode"
                    );
                    ensure!(
                        !control.resources.is_empty()
                            && control.resources.iter().all(|joint| !joint.is_empty()),
                        "Robot Control did not supply teaching resources"
                    );
                    Ok((
                        control.resources.clone(),
                        &control.grant_until,
                        GrantKind::Teaching(kind),
                    ))
                });
            }
            _ => {}
        }

        let grant = self
            .grant
            .as_ref()
            .context("Acquire the control resource first")?;
        let command = match (op, &grant.kind) {
            (Operation::Hold, GrantKind::Joints(_))
            | (Operation::EnablePlayback, GrantKind::Teaching(TeachingMode::Playback)) => {
                Command::HoldAndEnable
            }
            (Operation::Position(position_rad), GrantKind::Joints(joints)) if joints.len() == 1 => {
                ensure!(
                    position_rad.is_finite(),
                    "Use a finite joint position in radians"
                );
                Command::Positions(vec![JointPosition {
                    joint: joints[0].clone(),
                    position_rad,
                }])
            }
            (Operation::Positions(targets), GrantKind::Joints(joints)) => {
                ensure!(!targets.is_empty(), "Supply at least one joint target");
                for target in &targets {
                    ensure!(
                        target.position_rad.is_finite(),
                        "Use finite joint positions in radians"
                    );
                    ensure!(
                        joints.iter().any(|j| j == &target.joint),
                        "Joint {} is not part of the active grant",
                        target.joint
                    );
                }
                Command::Positions(targets)
            }
            (Operation::Gimbal(command), GrantKind::Gimbal) => Command::Gimbal(command),
            (Operation::Playback(waypoints), GrantKind::Teaching(TeachingMode::Playback)) => {
                Command::Playback {
                    sequence: number,
                    waypoints,
                }
            }
            _ => anyhow::bail!("The original grant has another control scope"),
        };
        Ok((
            Request::Submit {
                number,
                grant: grant.id,
                until: grant.until.clone(),
                command,
            },
            None,
        ))
    }

    fn acquire_request<'a>(
        &self,
        number: u64,
        confirmed: &'a Outcome,
        select: impl FnOnce(
            &'a Option<onboard_robot_control_sdk::JointControl>,
            &'a Option<onboard_robot_control_sdk::GimbalControl>,
            Option<&'a onboard_robot_control_sdk::TeachingControl>,
        ) -> Result<(Vec<String>, &'a Option<BootTime>, GrantKind)>,
    ) -> Result<(Request, Option<GrantKind>)> {
        ensure!(
            self.grant.is_none(),
            "Close the current grant before acquiring another resource"
        );
        let Outcome::Mode {
            binding,
            mode,
            joint_control,
            gimbal_control,
            teaching_control,
            ..
        } = confirmed
        else {
            anyhow::bail!("Robot Control did not confirm the configured mode");
        };
        let (resources, until, kind) =
            select(joint_control, gimbal_control, teaching_control.as_deref())?;
        Ok((
            Request::Acquire {
                number,
                binding: binding.clone(),
                mode: mode.clone(),
                resources,
                until: deadline(until.as_ref())?.clone(),
            },
            Some(kind),
        ))
    }

    pub(super) fn sent(&mut self, number: u64) {
        self.last_number = Some(number);
    }

    pub(super) fn observe(
        &mut self,
        kind: GrantKind,
        request: &Request,
        outcome: &Outcome,
    ) -> Result<()> {
        if let Request::Acquire {
            resources,
            binding,
            mode,
            ..
        } = request
            && let Outcome::Granted {
                grant,
                resources: supplied,
                binding: actual,
                mode: actual_mode,
                until,
                ..
            } = outcome
        {
            ensure!(
                supplied == resources && actual == binding && actual_mode == mode,
                "Robot Control returned another control scope"
            );
            self.grant = Some(Grant {
                id: *grant,
                kind,
                until: deadline(Some(until))?.clone(),
            });
        }
        Ok(())
    }

    pub(super) fn release(&mut self, outcome: &Outcome) -> bool {
        let matched = self.grant.as_ref().is_some_and(
            |current| matches!(outcome, Outcome::Closed { grant, .. } if *grant == current.id),
        );
        if matched {
            self.grant = None;
        }
        matched
    }

    pub(super) fn has_grant(&self) -> bool {
        self.grant.is_some()
    }

    pub(super) fn retain_grant(&mut self, outcome: &Outcome) -> bool {
        let active = self.grant.as_ref().is_some_and(|current| {
            matches!(outcome, Outcome::Granted { grant, until, .. } if *grant == current.id && *until == current.until)
        });
        if !active {
            self.grant = None;
        }
        active
    }
}

fn deadline(value: Option<&BootTime>) -> Result<&BootTime> {
    value
        .filter(|stamp| !stamp.boot.is_empty())
        .context("Robot Control did not supply an operation deadline")
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_robot_control_sdk::{JointControl, JointLimit};

    #[test]
    fn keeps_provider_cutoffs_and_original_numbers_at_full_width() -> Result<()> {
        let maximum = u64::MAX;
        let stamp = |ns| BootTime {
            boot: "board-boot".into(),
            ns,
        };
        let mode = Outcome::Mode {
            mode: "jog".into(),
            binding: "board".into(),
            model_sha256: None,
            joint_control: Some(JointControl {
                limits: vec![JointLimit {
                    joint: "axis".into(),
                    min_rad: -1.0,
                    max_rad: 1.0,
                }],
                grant_until: Some(stamp(maximum)),
            }),
            gimbal_control: None,
            teaching_control: None,
            walk_control: None,
        };
        let acquire = || Operation::Acquire("axis".into());
        let mut jog = Jog::default();
        let (request, kind) = jog.request(maximum - 1, acquire(), &mode)?;
        assert!(
            matches!(request, Request::Acquire { number, ref until, .. } if number == maximum - 1 && until.ns == maximum)
        );
        assert_eq!(jog.request(maximum - 1, acquire(), &mode)?.0, request);
        jog.sent(maximum - 1);
        assert!(jog.request(maximum - 1, acquire(), &mode).is_err());

        let cutoff = stamp(maximum - 42);
        let outcome = Outcome::Granted {
            resources: vec!["axis".into()],
            binding: "board".into(),
            mode: "jog".into(),
            device_generation: 1,
            grant: maximum,
            until: cutoff.clone(),
        };
        jog.observe(kind.expect("Acquire kind"), &request, &outcome)?;
        let (request, kind) = jog.request(maximum, Operation::Position(-0.125), &mode)?;
        assert!(kind.is_none());
        assert_eq!(
            request,
            Request::Submit {
                number: maximum,
                grant: maximum,
                until: cutoff,
                command: Command::Positions(vec![JointPosition {
                    joint: "axis".into(),
                    position_rad: -0.125
                }]),
            }
        );
        Ok(())
    }
}
