class_name TrafficSpawner
extends RefCounted

# Handles balanced spawning at ENDPOINT nodes.
# Supports finite sandbox waves (`max_total_spawns > 0`), continuous spawning (`0`),
# and future puzzle-level demand plans (fixed vehicle counts per entry -> exit).

var spawn_rate_per_sec: float = 2.0 # Vehicles per second across the network
var max_total_spawns: int = 200     # Total vehicles to spawn before stopping (0 = unlimited)
var _accum: float = 0.0
var _rng: RandomNumberGenerator = RandomNumberGenerator.new()

var valid_od_pairs: Array[Dictionary] = [] # [{"from_node_id", "to_node_id"}]
var _demand_plan: Array[Dictionary] = []   # Optional: [{"from_node_id", "to_node_id", "remaining"}]
var use_demand_plan: bool = false

func _init(seed_val: int = 20260505) -> void:
	_rng.seed = seed_val

func reset(seed_val: int = 20260505) -> void:
	_accum = 0.0
	_rng.seed = seed_val

func refresh_valid_pairs(rgraph: RouteGraph, allow_lane_changes: bool = true) -> void:
	valid_od_pairs = rgraph.get_valid_od_pairs(allow_lane_changes)

func set_demand_plan(plan: Array[Dictionary]) -> void:
	_demand_plan.clear()
	for item in plan:
		var rem: int = int(item.get("remaining", 0))
		if rem > 0:
			_demand_plan.append({
				"from_node_id": str(item.get("from_node_id", "")),
				"to_node_id": str(item.get("to_node_id", "")),
				"remaining": rem
			})
	use_demand_plan = not _demand_plan.is_empty()

func clear_demand_plan() -> void:
	_demand_plan.clear()
	use_demand_plan = false

func is_spawn_limit_reached(sim: TrafficSimulation) -> bool:
	return (not use_demand_plan) and max_total_spawns > 0 and sim.total_spawned >= max_total_spawns

# Advances spawn timer and asks `sim` to try spawning vehicles.
func step(dt: float, sim: TrafficSimulation) -> int:
	if spawn_rate_per_sec <= 0.001:
		return 0
	if is_spawn_limit_reached(sim):
		return 0
	if sim.vehicles.size() >= sim.config.max_vehicles:
		return 0

	var interval: float = 1.0 / spawn_rate_per_sec
	_accum += dt
	var spawned_now: int = 0
	var max_per_tick: int = 4
	while _accum >= interval and spawned_now < max_per_tick:
		_accum -= interval
		if is_spawn_limit_reached(sim) or sim.vehicles.size() >= sim.config.max_vehicles:
			break
		if _try_spawn_one(sim):
			spawned_now += 1
		else:
			# Back off gently when all entry lanes are temporarily full
			_accum = minf(_accum, interval * 0.5)
			break
	return spawned_now

func _try_spawn_one(sim: TrafficSimulation) -> bool:
	if use_demand_plan:
		return _try_spawn_from_plan(sim)
	return _try_spawn_random_od(sim)

func _try_spawn_from_plan(sim: TrafficSimulation) -> bool:
	var active_indices: Array[int] = []
	for i in range(_demand_plan.size()):
		if int(_demand_plan[i]["remaining"]) > 0:
			active_indices.append(i)
	if active_indices.is_empty():
		return false

	var attempts: int = mini(active_indices.size(), 6)
	for _a in range(attempts):
		var pick_pos: int = _rng.randi_range(0, active_indices.size() - 1)
		var plan_idx: int = active_indices[pick_pos]
		active_indices.remove_at(pick_pos)
		var entry: Dictionary = _demand_plan[plan_idx]
		var src_id: String = str(entry["from_node_id"])
		var dst_id: String = str(entry["to_node_id"])
		if sim.try_spawn_between(src_id, dst_id):
			entry["remaining"] = int(entry["remaining"]) - 1
			return true
	return false

func _try_spawn_random_od(sim: TrafficSimulation) -> bool:
	var n: int = valid_od_pairs.size()
	if n == 0:
		return false
	var start_idx: int = _rng.randi_range(0, n - 1)
	var attempts: int = mini(n, 6)
	for k in range(attempts):
		var pair: Dictionary = valid_od_pairs[(start_idx + k) % n]
		var src_id: String = str(pair["from_node_id"])
		var dst_id: String = str(pair["to_node_id"])
		if sim.try_spawn_between(src_id, dst_id):
			return true
	return false
