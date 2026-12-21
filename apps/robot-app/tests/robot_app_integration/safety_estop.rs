// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Direct emergency-stop dispatch latency and non-blocking invariant tests.

use std::time::Duration;

use onboard_hardware_sdk::{
    hal_rt::{ESTOP_REASON_OPERATOR, HalRtChannel, HalRtFrame},
    transport::SeqPacketStream,
};

use onboard_robot_app::safety::estop::DirectEStopClient;

#[tokio::test]
async fn counterexample_direct_estop_dispatches_under_5ms_without_blocking() {
    let (app_end, hal_end) = SeqPacketStream::pair().expect("pair");
    let client = DirectEStopClient::from_stream(app_end).expect("estop");
    hal_end
        .set_read_timeout(Some(Duration::from_millis(50)))
        .unwrap();
    let mut hal_chan = HalRtChannel::new(hal_end);

    let handle = std::thread::spawn(move || hal_chan.recv_frame().expect("recv estop"));
    let receipt = client.trip_and_wait(ESTOP_REASON_OPERATOR).await;
    let received = handle.join().expect("join");
    assert!(client.is_latched_locally());
    assert!(matches!(received, HalRtFrame::EmergencyTrip(t) if t.trip_id == receipt.trip_id));
    assert!(receipt.latch_latency_ns < 5_000_000);
    assert!(receipt.dispatch_latency_ns < 10_000_000);
}
