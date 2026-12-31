use super::*;
use serde_json::json;
use sha2::{Digest, Sha256};
use std::fs;

#[test]
fn local_stop_precedes_claims_and_global_conflicts_are_distinct() {
    let profiles = Profiles::warehouse().unwrap();
    let mut world = World::reset(
        vec![[0, 0], [1, 0], [1, 1]],
        vec![[0, 0], [1, 1]],
        vec![1, 2],
    )
    .unwrap();
    let first = world.step_sensed(&[2, 3], &profiles, &[false; 2]).unwrap();
    assert_eq!(first.processing, ["TRAFFIC"; 2]);
    assert_eq!(first.simultaneous, [0, 1]);
    let second = world
        .step_sensed(&[2, 3], &profiles, &[true, false])
        .unwrap();
    assert_eq!(second.processing, ["SAFETY", "PASS"]);
    let third = world.step_sensed(&[2, 0], &profiles, &[false; 2]).unwrap();
    assert_eq!(third.processing, ["TRAFFIC", "BUSY"]);
    assert!(third.simultaneous.is_empty());
    assert!(world.step(&[0, 0], &profiles).is_err());
    assert!(world.step_sensed(&[0, 0], &profiles, &[false]).is_err());
}

#[test]
fn sensor_braking_preserves_motion_and_endpoint_protection_until_clear() {
    let profiles = Profiles::warehouse().unwrap();
    let mut world = World::reset(
        vec![[0, 0], [1, 0], [2, 0]],
        vec![[0, 0], [2, 0]],
        vec![1, 3],
    )
    .unwrap();
    let mut f = world.step_sensed(&[2, 0], &profiles, &[false; 2]).unwrap();
    for _ in 0..5 {
        f = world.step_sensed(&[0; 2], &profiles, &[false; 2]).unwrap();
    }
    for _ in 0..2 {
        let before = f.positions[0][0];
        for tick in 0..12 {
            let next = world
                .step_sensed(&[0, 4], &profiles, &[true, false])
                .unwrap();
            assert_eq!(next.processing, ["BUSY", "TRAFFIC"]);
            assert_eq!(next.brake_starts == [0], tick == 0);
            assert!(next.positions[0][0] >= f.positions[0][0]);
            assert!(next.remaining[0] > 0);
            if tick >= 8 {
                assert_eq!(next.positions[0], f.positions[0]);
            }
            f = next;
        }
        assert!(f.positions[0][0] > before && f.positions[0][0] < 1.);
        f = world.step_sensed(&[0; 2], &profiles, &[false; 2]).unwrap();
    }
    while f.remaining[0] > 0 {
        assert!(f.tick < 100);
        f = world.step_sensed(&[0; 2], &profiles, &[false; 2]).unwrap();
    }
    assert_eq!(f.cells[0], [1, 0]);
    assert_eq!(f.positions[0], [1., 0.]);
}

#[test]
fn rest_to_rest_profiles_include_turn_and_arrival_holds() {
    let profiles = Profiles::new().unwrap();
    for (action, goal, turn_ticks) in [(2, [1, 0], 0), (1, [0, 1], 18), (4, [-1, 0], 28)] {
        let mut world = World::reset(vec![[0, 0], goal], vec![[0, 0]], vec![1]).unwrap();
        let mut frame = world.step(&[action], &profiles).unwrap();
        assert_eq!(frame.processing, ["PASS"]);
        assert_eq!(frame.remaining[0], turn_ticks + 22);
        while frame.remaining[0] != 0 {
            assert_eq!(frame.cells[0], [0, 0]);
            if frame.tick <= turn_ticks as u64 {
                assert_eq!(frame.positions[0], [0.0, 0.0]);
                assert!(frame.yaw_radians[0] > 0.0);
            }
            frame = world.step(&[0], &profiles).unwrap();
            assert_eq!(frame.processing, ["BUSY"]);
        }
        assert_eq!(frame.cells[0], goal);
        assert_eq!(frame.positions[0], goal.map(f64::from));
        assert_eq!(frame.headings[0], action - 1);
        assert_eq!(frame.tick, (turn_ticks + 23) as u64);
    }
}

#[test]
fn occupied_at_start_is_blocked_through_the_last_tick_of_a_move() {
    let profiles = Profiles::new().unwrap();
    let mut world = World::reset(
        vec![[0, 0], [1, 0], [2, 0], [3, 0]],
        vec![[0, 0], [1, 0], [3, 0]],
        vec![1, 1, 3],
    )
    .unwrap();
    let frame = world.step(&[2, 2, 0], &profiles).unwrap();
    assert_eq!(frame.processing, ["TRAFFIC", "PASS", "PASS"]);
    for _ in 0..22 {
        let frame = world.step(&[2, 0, 4], &profiles).unwrap();
        assert_eq!(frame.processing, ["TRAFFIC", "BUSY", "TRAFFIC"]);
    }
    let frame = world.step(&[2, 0, 4], &profiles).unwrap();
    assert_eq!(frame.processing, ["PASS", "PASS", "TRAFFIC"]);
}

#[test]
fn same_target_and_edge_swap_reject_every_contender() {
    let profiles = Profiles::new().unwrap();
    let starts = vec![[-1, 0], [0, -1], [1, 0], [0, 1]];
    let mut free = starts.clone();
    free.push([0, 0]);
    let mut world = World::reset(free, starts.clone(), vec![1, 0, 3, 2]).unwrap();
    let frame = world.step(&[2, 1, 4, 3], &profiles).unwrap();
    assert_eq!(frame.processing, ["TRAFFIC"; 4]);
    assert_eq!(frame.cells, starts);
    let pair = vec![[0, 0], [1, 0]];
    let mut world = World::reset(pair.clone(), pair, vec![1, 3]).unwrap();
    assert_eq!(
        world.step(&[2, 4], &profiles).unwrap().processing,
        ["TRAFFIC"; 2]
    );
    assert_eq!(
        world.step(&[1, 0], &profiles).unwrap().processing,
        ["BLOCKED", "PASS"]
    );
}

#[test]
fn packed_queue_can_open_at_the_tail_without_a_corridor_lock() {
    let profiles = Profiles::new().unwrap();
    let mut world = World::reset(
        (1..=14).map(|x| [x, 2]).collect(),
        (5..=10).map(|x| [x, 2]).collect(),
        vec![1, 1, 1, 3, 3, 3],
    )
    .unwrap();
    let frame = world.step(&[4, 4, 0, 0, 0, 0], &profiles).unwrap();
    assert_eq!(frame.processing[..2], ["PASS", "TRAFFIC"]);
    assert_eq!(frame.remaining[0], 50);
    for _ in 0..50 {
        world.step(&[0; 6], &profiles).unwrap();
    }
    let frame = world.step(&[0, 4, 0, 0, 0, 0], &profiles).unwrap();
    assert_eq!(frame.cells[0], [4, 2]);
    assert_eq!(frame.processing[1], "PASS");
}

#[test]
fn malformed_commands_and_overlapping_starts_are_rejected() {
    let mut lab = Lab {
        profiles: Profiles::new().unwrap(),
        world: None,
        use_warehouse: false,
        warehouse: None,
        actor: None,
        policy: None,
    };
    assert!(lab.handle(br#"{"op":"step","actions":[0]}"#).is_err());
    let reset = br#"{"op":"reset","free":[[1,1]],"starts":[[1,1]],"headings":[0]}"#;
    let reply = lab.handle(reset).unwrap();
    let frame = serde_json::to_value(reply).unwrap();
    assert_eq!(frame["tick"], 0);
    assert_eq!(frame["cells"], json!([[1, 1]]));
    assert!(lab.handle(br#"{"op":"step","actions":[5]}"#).is_err());
    assert!(lab.handle(br#"{"op":"step","actions":[]}"#).is_err());
    assert!(World::reset(vec![[1, 1]], vec![[1, 1], [1, 1]], vec![0, 0]).is_err());
    assert!(World::reset(vec![[1, 1]], vec![[1, 1]], vec![4]).is_err());
}

#[test]
fn table_probe_checks_both_digests_and_does_not_fall_back_on_a_tie() {
    let package = tempfile::tempdir().unwrap();
    let root = package.path();
    let mut data = Vec::new();
    for (key, scores) in [(0_i64, [0_f32; 5]), (0, [4., 2., 0., 2., 0.])] {
        data.extend(key.to_le_bytes());
        for score in scores {
            data.extend(score.to_le_bytes());
        }
    }
    let manifest = json!({
        "revision": 5, "contract": "5.3.0-draft", "primaryRows": 1, "secondaryRows": 1,
        "actionOrder": ["WAIT", "NORTH", "EAST", "SOUTH", "WEST"],
        "radices": [9,9,4,10,10,10,10,3,5,2,16,3],
        "metadata": {}, "sha256": format!("{:x}", Sha256::digest(&data))
    });
    let raw = serde_json::to_vec(&manifest).unwrap();
    fs::write(root.join("manifest.json"), &raw).unwrap();
    fs::write(root.join("policy.bin"), &data).unwrap();
    assert!(Policy::load(root).is_err());
    fs::write(
        root.join("manifest.sha256"),
        format!("{:x}\n", Sha256::digest(&raw)),
    )
    .unwrap();
    let policy = Policy::load(root).unwrap();
    let mut state = [0; 12];
    assert_eq!(policy.lookup(state).unwrap(), ([0.; 5], "primary"));
    state[0] = 8;
    assert_eq!(
        policy.lookup(state).unwrap(),
        ([4., 2., 0., 2., 0.], "secondary")
    );
    state[11] = 1;
    assert_eq!(
        policy.lookup(state).unwrap(),
        ([4., 0., 0., 0., 0.], "missing")
    );
    let open = [8, 8, 1, 5, 7, 1, 1, 0, 0, 0, 3, 0];
    assert_eq!(
        policy.lookup(open).unwrap(),
        ([2., 3., 3., 0., 0.], "missing")
    );
    state[11] = 3;
    assert!(policy.lookup(state).is_err());
    data[0] = 1;
    fs::write(root.join("policy.bin"), data).unwrap();
    assert!(Policy::load(root).is_err());
}

#[test]
fn decide_ranks_all_five_without_world_and_keeps_first_tied_maximum() {
    // After five stationary ticks the eastward goal is occupied. North and
    // east tie even though only east shortens the route. Neither is masked.
    let state = [5, 4, 1, 5, 2, 1, 1, 1, 0, 0, 2, 0];
    let mut row = 2_844_304_326_i64.to_le_bytes().to_vec();
    for score in [0_f32, 3., 3., 0., 0.] {
        row.extend(score.to_le_bytes());
    }
    let directory = tempfile::tempdir().unwrap();
    let root = directory.path();
    fs::write(root.join("policy.bin"), &row).unwrap();
    let load = json!({"op": "load", "directory": root}).to_string();
    let input = json!({
        "op": "decide", "cell": [0, 0], "heading": 1, "bins": [5, 2, 1, 1],
        "elapsed": 5, "privateBit": 0, "completedAction": 0, "waitTicks": 5
    });
    let mut lab = Lab {
        profiles: Profiles::new().unwrap(),
        world: None,
        use_warehouse: false,
        warehouse: None,
        actor: None,
        policy: None,
    };
    for metadata in [
        json!({}),
        json!({"variant": "no_memory"}),
        json!({"variant": "r5"}),
    ] {
        let manifest = json!({
            "revision": 5, "contract": "5.3.0-draft", "primaryRows": 1, "secondaryRows": 0,
            "actionOrder": ["WAIT", "NORTH", "EAST", "SOUTH", "WEST"],
            "radices": [9,9,4,10,10,10,10,3,5,2,16,3],
            "metadata": metadata, "sha256": format!("{:x}", Sha256::digest(&row))
        });
        let raw = serde_json::to_vec(&manifest).unwrap();
        fs::write(root.join("manifest.json"), &raw).unwrap();
        fs::write(
            root.join("manifest.sha256"),
            format!("{:x}\n", Sha256::digest(&raw)),
        )
        .unwrap();
        lab.handle(load.as_bytes()).unwrap();
        lab.handle(br#"{"op":"prepare","free":[[0,0],[0,1],[1,0]],"goal":[1,0]}"#)
            .unwrap();
        let query = json!({"op": "scores", "state": state}).to_string();
        let ranks = lab.handle(query.as_bytes()).unwrap();
        assert_eq!(serde_json::to_value(ranks).unwrap()["source"], "primary");
        let result = lab.handle(input.to_string().as_bytes());
        if manifest["metadata"]["variant"] != "r5" {
            assert!(result.is_err());
            continue;
        }
        let reply = serde_json::to_value(result.unwrap()).unwrap();
        assert_eq!(reply["state"], json!(state));
        assert_eq!(reply["source"], "primary");
        assert_eq!(reply["scores"], json!([0., 3., 3., 0., 0.]));
        assert_eq!(reply["action"], 1);
        let mut later = input.clone();
        later["elapsed"] = json!(50);
        later["waitTicks"] = json!(50);
        let miss = lab.handle(later.to_string().as_bytes()).unwrap();
        let reply = serde_json::to_value(miss).unwrap();
        assert_eq!(reply["source"], "missing");
        assert_eq!(reply["action"], 0);
        assert!(lab.world.is_none());
    }
}

#[test]
fn motion_memory_tracks_repeated_yields_and_expires_at_six_hundred_ticks() {
    let mut actor = Actor::prepare((0..=7).map(|x| [x, 0]).collect(), [7, 0]).unwrap();
    for (x, motion, tick, expected) in [
        (2, 0, 0, 0),
        (1, 4, 51, 1),
        (2, 2, 102, 2),
        (2, 0, 103, 2),
        (1, 4, 154, 1),
        (2, 2, 205, 2),
        (2, 0, 753, 2),
        (2, 0, 754, 0),
    ] {
        let observation = Observation {
            cell: [x, 0],
            heading: if motion == 4 { 3 } else { 1 },
            bins: [1, 7, 1, 5],
            elapsed: tick,
            private_bit: 0,
            completed_action: motion,
            wait_ticks: 0,
        };
        let state = actor.observe(observation).unwrap();
        assert_eq!(state[10], 2);
        assert_eq!(state[11], expected);
    }
}

#[test]
fn two_equal_static_choices_remain_visible_and_disconnected_cell_is_rejected() {
    let free = vec![[0, 0], [0, 1], [1, 0], [1, 1], [3, 3]];
    let mut actor = Actor::prepare(free, [1, 1]).unwrap();
    let mut input = Observation {
        cell: [3, 3],
        heading: 0,
        bins: [5, 5, 1, 1],
        elapsed: 51,
        private_bit: 1,
        completed_action: 0,
        wait_ticks: 51,
    };
    assert!(actor.observe(input).is_err());
    input.cell = [0, 0];
    assert_eq!(
        actor.observe(input).unwrap(),
        [5, 5, 0, 5, 5, 1, 1, 2, 0, 1, 3, 0]
    );
}

#[test]
fn one_way_rejects_reverse_independently_of_policy() {
    let profiles = Profiles::new().unwrap();
    let cells = vec![[0, 0], [1, 0]];
    let mut world = World::reset(cells.clone(), cells, vec![1, 3]).unwrap();
    world.restrict(vec![[[0, 0], [1, 0]]]).unwrap();
    let frame = world.step(&[2, 4], &profiles).unwrap();
    assert_eq!(frame.processing, ["BLOCKED", "TRAFFIC"]);
    assert!(world.restrict(vec![[[0, 0], [2, 0]]]).is_err());
}

#[test]
fn warehouse_motion_is_direction_independent_and_keeps_endpoint_reservations() {
    let profiles = Profiles::warehouse().unwrap();
    let mut duration = None;
    for (action, goal) in [(2, [1, 0]), (1, [0, 1]), (3, [0, -1]), (4, [-1, 0])] {
        let mut world = World::reset(vec![[0, 0], goal], vec![[0, 0]], vec![1]).unwrap();
        let mut frame = world.step(&[action], &profiles).unwrap();
        assert_eq!(frame.processing, ["PASS"]);
        assert_eq!(frame.headings, [action - 1]);
        while frame.remaining[0] != 0 {
            frame = world.step(&[0], &profiles).unwrap();
            assert_eq!(frame.processing, ["BUSY"]);
        }
        assert_eq!(frame.cells, [goal]);
        assert_eq!(*duration.get_or_insert(frame.tick), frame.tick);
        world.restart(vec![goal], vec![1]).unwrap();
        world.restrict(vec![[goal, [0, 0]]]).unwrap();
        assert_eq!(
            world
                .step(&[(action + 1) % 4 + 1], &profiles)
                .unwrap()
                .processing,
            ["BLOCKED"]
        );
    }
}

#[test]
fn warehouse_fleet_enforces_zones_and_speed_until_restart() {
    let profiles = Profiles::warehouse().unwrap();
    let cells = (0..4).flat_map(|x| [[x, 0], [x, 1]]).collect();
    let starts = vec![[0, 0], [1, 0], [2, 0], [3, 0]];
    let mut world = World::reset(cells, starts.clone(), vec![0; 4]).unwrap();
    let units = json!([
        {"bounds":[0,0,3,0],"speed":10},
        {"bounds":[0,0,3,1],"speed":10},
        {"bounds":[0,0,3,1],"speed":8},
        {"bounds":[0,0,3,1],"speed":6}
    ]);
    world
        .configure(serde_json::from_value(units).unwrap())
        .unwrap();
    let f = world.step(&[1; 4], &profiles).unwrap();
    assert_eq!(f.processing[0], "BLOCKED");
    assert!(f.remaining[1] < f.remaining[2] && f.remaining[2] < f.remaining[3]);
    world.restart(starts, vec![0; 4]).unwrap();
    let f = world.step(&[1; 4], &profiles).unwrap();
    assert_eq!(f.remaining, vec![f.remaining[1]; 4]);
}

#[test]
fn warehouse_motion_limits_are_independent() {
    let profiles = Profiles::warehouse().unwrap();
    let cells = (0..3).flat_map(|x| [[x, 0], [x, 1]]).collect();
    let starts = vec![[0, 0], [1, 0], [2, 0]];
    let mut world = World::reset(cells, starts, vec![0; 3]).unwrap();
    let units = json!([
        {"bounds":[0,0,2,1],"speed":10},
        {"bounds":[0,0,2,1],"speed":10,"dynamics":[5,5,40]},
        {"bounds":[0,0,2,1],"speed":10,"dynamics":[20,30,10]}
    ]);
    world
        .configure(serde_json::from_value(units).unwrap())
        .unwrap();
    let f = world.step(&[1; 3], &profiles).unwrap();
    assert!(f.remaining[0] < f.remaining[1] && f.remaining[0] < f.remaining[2]);
    assert!(Profiles::warehouse_at([10, 0, 30, 300]).is_err());
    for speed in 1..=30 {
        Profiles::warehouse_at([speed, 20, 30, 300]).unwrap();
    }
    Profiles::warehouse_at([1, 1, 1, 1]).unwrap();
}
