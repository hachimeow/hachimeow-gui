use anyhow::{ensure, Context, Result};
use can_transport::CanBus;
use hex_arm::hardware::BusConfig;
use hex_motor::{
    canopen::sdo,
    meow_motor::{MeowMotorManager, MeowMotorManagerOptions},
};
use std::{sync::Arc, time::Duration};
use tokio::task::JoinSet;

pub(super) async fn clear_errors(bus: Arc<dyn CanBus>, config: &BusConfig) -> Result<Vec<u8>> {
    let nodes: Vec<_> = config
        .arm_nodes
        .iter()
        .copied()
        .chain(config.tool.map(|t| t.node_id))
        .collect();
    clear_faulted_nodes(bus, config, &nodes).await
}

pub(super) async fn clear_faulted_nodes(
    bus: Arc<dyn CanBus>,
    config: &BusConfig,
    nodes: &[u8],
) -> Result<Vec<u8>> {
    for (i, node) in nodes.iter().enumerate() {
        ensure!(
            !nodes[..i].contains(node)
                && (config.arm_nodes.contains(node)
                    || config.tool.is_some_and(|t| t.node_id == *node)),
            "unexpected clear target 0x{node:02X}"
        );
    }
    let options = MeowMotorManagerOptions {
        heartbeat_node_id: config.host_id,
        broadcast_heartbeat: config.manage_heartbeat,
        auto_identify: false,
        ..Default::default()
    };
    let sdo_timeout = options.sdo_timeout;
    let heartbeat_timeout = options.nmt_confirm_timeout;
    let manager = Arc::new(MeowMotorManager::new(bus.clone(), options)?);
    // Finish identifying and checking every target before writing to any drive.
    let mut checks = JoinSet::new();
    for &node in nodes {
        let bus = bus.clone();
        let manager = manager.clone();
        checks.spawn(async move {
            let mut events = manager.subscribe_events();
            tokio::time::timeout(heartbeat_timeout, async {
                while !manager
                    .status(node)
                    .is_ok_and(|s| s.connection.online && s.connection.last_heartbeat.is_some())
                {
                    let _ = events.recv().await;
                }
            })
            .await
            .with_context(|| format!("node 0x{node:02X}: timed out waiting for heartbeat"))?;
            manager
                .identify(node)
                .await
                .with_context(|| format!("node 0x{node:02X}: identify Meow Motor"))?;
            Ok(needs_clear(bus.as_ref(), node, sdo_timeout)
                .await?
                .then_some(node))
        });
    }
    let faulted = collect_nodes(checks, nodes).await?;
    let mut clears = JoinSet::new();
    for &node in &faulted {
        let bus = bus.clone();
        let manager = manager.clone();
        clears.spawn(async move {
            // The mode can change while the remaining joints are being inspected.
            if !needs_clear(bus.as_ref(), node, sdo_timeout).await? {
                return Ok(None);
            }
            manager
                .clear_error(node)
                .await
                .with_context(|| format!("node 0x{node:02X}: clear motor error"))?;
            let (mode, detail) = read_state(bus.as_ref(), node, sdo_timeout).await?;
            ensure!(
                mode == 0 && detail == 0,
                "node 0x{node:02X}: clear not confirmed (mode 0x{mode:02X}, error 0x{detail:04X})"
            );
            Ok(Some(node))
        });
    }
    collect_nodes(clears, &faulted).await
}

async fn collect_nodes(mut tasks: JoinSet<Result<Option<u8>>>, order: &[u8]) -> Result<Vec<u8>> {
    let mut selected = Vec::new();
    let mut errors = Vec::new();
    // Returning early would cancel other drives' already-issued operations.
    while let Some(outcome) = tasks.join_next().await {
        match outcome {
            Ok(Ok(Some(node))) => selected.push(node),
            Ok(Ok(None)) => {}
            Ok(Err(e)) => errors.push(format!("{e:#}")),
            Err(e) => errors.push(e.to_string()),
        }
    }
    ensure!(errors.is_empty(), "{}", errors.join(", "));
    Ok(order
        .iter()
        .copied()
        .filter(|n| selected.contains(n))
        .collect())
}

async fn needs_clear(bus: &dyn CanBus, node: u8, timeout: Duration) -> Result<bool> {
    let (mode, detail) = read_state(bus, node, timeout).await?;
    let faulted = is_clearable_fault(mode, detail);
    ensure!(
        mode == 0 || faulted,
        "node 0x{node:02X}: expected Disabled or fault mode, observed mode 0x{mode:02X}, error 0x{detail:04X}"
    );
    Ok(faulted)
}

pub(super) fn is_clearable_fault(mode: u8, detail: u16) -> bool {
    matches!(mode, 0xA1..=0xA6 | 0xAF) || (mode == 0 && detail != 0)
}

async fn read_state(bus: &dyn CanBus, node: u8, timeout: Duration) -> Result<(u8, u16)> {
    let mode = sdo::upload_u8(bus, node, 0x4402, 0, Some(timeout))
        .await
        .with_context(|| format!("node 0x{node:02X}: read motor mode"))?;
    let detail = sdo::upload_u16(bus, node, 0x453F, 0, Some(timeout))
        .await
        .with_context(|| format!("node 0x{node:02X}: read motor error"))?;
    Ok((mode, detail))
}
