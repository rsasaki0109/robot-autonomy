//! The node as a lifecycle node, which Nav2's `lifecycle_manager` starts,
//! pauses and stops: configured, the brain runs; active, goals are taken.

use crate::actions::Poll;
use crate::brain::Brain;
use crate::node::Node;
use futures::{FutureExt, StreamExt};
use r2r::lifecycle_msgs::msg;
use r2r::lifecycle_msgs::srv::{
    ChangeState, GetAvailableStates, GetAvailableTransitions, GetState,
};
use r2r::{log_error, log_info, Publisher, QosProfile};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::atomic::Ordering::SeqCst;
use std::sync::Arc;

/// A state's id and label.
type State = (u8, &'static str);

const UNCONFIGURED: State = (1, "unconfigured");
const INACTIVE: State = (2, "inactive");
const ACTIVE: State = (3, "active");
const FINALIZED: State = (4, "finalized");
const STATES: [State; 11] = [
    (0, "unknown"),
    UNCONFIGURED,
    INACTIVE,
    ACTIVE,
    FINALIZED,
    (10, "configuring"),
    (11, "cleaningup"),
    (12, "shuttingdown"),
    (13, "activating"),
    (14, "deactivating"),
    (15, "errorprocessing"),
];

const CONFIGURE: u8 = 1;
const CLEANUP: u8 = 2;
const ACTIVATE: u8 = 3;
const DEACTIVATE: u8 = 4;

/// The transitions: id, label, from, to.
const TRANSITIONS: [(u8, &str, State, State); 7] = [
    (CONFIGURE, "configure", UNCONFIGURED, INACTIVE),
    (CLEANUP, "cleanup", INACTIVE, UNCONFIGURED),
    (ACTIVATE, "activate", INACTIVE, ACTIVE),
    (DEACTIVATE, "deactivate", ACTIVE, INACTIVE),
    (5, "shutdown", UNCONFIGURED, FINALIZED),
    (6, "shutdown", INACTIVE, FINALIZED),
    (7, "shutdown", ACTIVE, FINALIZED),
];

fn state_msg((id, label): State) -> msg::State {
    msg::State {
        id,
        label: label.to_owned(),
    }
}

fn transition_msg(id: u8, label: &str) -> msg::Transition {
    msg::Transition {
        id,
        label: label.to_owned(),
    }
}

struct Lifecycle {
    node: Arc<Node>,
    state: State,
    brain: Option<Brain>,
    events: Publisher<msg::TransitionEvent>,
}

impl Lifecycle {
    /// Make the transition of that label, or without one, of that id; whether
    /// it was made.
    fn change(&mut self, id: u8, label: &str) -> bool {
        let asked = TRANSITIONS.iter().find(|t| {
            t.2 == self.state
                && if label.is_empty() {
                    t.0 == id
                } else {
                    t.1 == label
                }
        });
        let Some(&(id, label, from, to)) = asked else {
            log_error!(
                &self.node.log,
                "no transition {id} '{label}' from {}",
                self.state.1
            );
            return false;
        };
        match id {
            CONFIGURE => match Brain::start(&self.node) {
                Ok(b) => self.brain = Some(b),
                Err(e) => {
                    log_error!(
                        &self.node.log,
                        "the brain, {}, did not start: {e}",
                        self.node.p.brain
                    );
                    return false;
                }
            },
            ACTIVATE => self.node.active.store(true, SeqCst),
            DEACTIVATE => {
                self.node.active.store(false, SeqCst);
                self.node.set_goal(None, None);
                self.node.command([0.0; 3]);
            }
            CLEANUP => self.brain = None,
            _ => {
                self.node.active.store(false, SeqCst);
                self.brain = None;
            }
        }
        self.state = to;
        log_info!(&self.node.log, "{}", to.1);
        let _ = self.events.publish(&msg::TransitionEvent {
            transition: transition_msg(id, label),
            start_state: state_msg(from),
            goal_state: state_msg(to),
            ..Default::default()
        });
        true
    }

    fn transitions(&self, all: bool) -> Vec<msg::TransitionDescription> {
        let here = TRANSITIONS.iter().filter(|t| all || t.2 == self.state);
        here.map(|&(id, label, from, to)| msg::TransitionDescription {
            transition: transition_msg(id, label),
            start_state: state_msg(from),
            goal_state: state_msg(to),
        })
        .collect()
    }
}

fn answered(log: &str, sent: r2r::Result<()>) {
    if let Err(e) = sent {
        log_error!(log, "lifecycle answer not sent: {e}");
    }
}

/// The lifecycle's services; with `autostart`, the node made active.
pub fn servers(ros: &mut r2r::Node, node: &Arc<Node>) -> r2r::Result<Vec<Poll>> {
    let name = ros.fully_qualified_name()?;
    let of = |s: &str| format!("{name}/{s}");
    let qos = QosProfile::services_default;
    let life = Rc::new(RefCell::new(Lifecycle {
        node: node.clone(),
        state: UNCONFIGURED,
        brain: None,
        events: ros.create_publisher(&of("transition_event"), QosProfile::default())?,
    }));
    if node.p.autostart {
        let mut life = life.borrow_mut();
        let _ = life.change(CONFIGURE, "") && life.change(ACTIVATE, "");
    }

    let mut change = ros.create_service::<ChangeState::Service>(&of("change_state"), qos())?;
    let mut state = ros.create_service::<GetState::Service>(&of("get_state"), qos())?;
    let mut states =
        ros.create_service::<GetAvailableStates::Service>(&of("get_available_states"), qos())?;
    let mut next = ros.create_service::<GetAvailableTransitions::Service>(
        &of("get_available_transitions"),
        qos(),
    )?;
    let mut graph =
        ros.create_service::<GetAvailableTransitions::Service>(&of("get_transition_graph"), qos())?;
    let log = node.log.clone();
    // With `localise`, whoever waits for AMCL (Nav2's `waitUntilNav2Active`)
    // finds it up.
    let mut amcl = if node.p.localise {
        Some(ros.create_service::<GetState::Service>("/amcl/get_state", qos())?)
    } else {
        None
    };
    Ok(vec![Box::new(move || {
        while let Some(Some(r)) = amcl.as_mut().and_then(|a| a.next().now_or_never()) {
            let current_state = state_msg(ACTIVE);
            answered(&log, r.respond(GetState::Response { current_state }));
        }
        while let Some(Some(r)) = change.next().now_or_never() {
            let asked = &r.message.transition;
            let success = life.borrow_mut().change(asked.id, &asked.label);
            answered(&log, r.respond(ChangeState::Response { success }));
        }
        while let Some(Some(r)) = state.next().now_or_never() {
            let current_state = state_msg(life.borrow().state);
            answered(&log, r.respond(GetState::Response { current_state }));
        }
        while let Some(Some(r)) = states.next().now_or_never() {
            let available_states = STATES.map(state_msg).to_vec();
            answered(
                &log,
                r.respond(GetAvailableStates::Response { available_states }),
            );
        }
        while let Some(Some(r)) = next.next().now_or_never() {
            let available_transitions = life.borrow().transitions(false);
            answered(
                &log,
                r.respond(GetAvailableTransitions::Response {
                    available_transitions,
                }),
            );
        }
        while let Some(Some(r)) = graph.next().now_or_never() {
            let available_transitions = life.borrow().transitions(true);
            answered(
                &log,
                r.respond(GetAvailableTransitions::Response {
                    available_transitions,
                }),
            );
        }
        false
    })])
}
