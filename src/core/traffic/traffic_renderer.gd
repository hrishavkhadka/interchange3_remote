class_name TrafficRenderer
extends Node3D

# High-throughput vehicle renderer using a single MultiMeshInstance3D draw call
# plus an optional ImmediateMesh debug overlay (vehicle states, merge curves, bridges).

var show_debug_overlay: bool = false

var _mm_instance: MultiMeshInstance3D = MultiMeshInstance3D.new()
var _multimesh: MultiMesh = MultiMesh.new()
var _dbg_instance: MeshInstance3D = MeshInstance3D.new()
var _dbg_mesh: ImmediateMesh = ImmediateMesh.new()

const CAR_HEIGHT: float = 1.35
const ROAD_Y: float = 0.05

const CAR_PALETTE: Array[Color] = [
	Color(0.88, 0.24, 0.24),
	Color(0.24, 0.52, 0.90),
	Color(0.95, 0.82, 0.22),
	Color(0.28, 0.78, 0.40),
	Color(0.92, 0.56, 0.20),
	Color(0.82, 0.84, 0.88),
	Color(0.38, 0.42, 0.48),
	Color(0.68, 0.36, 0.86)
]

func _ready() -> void:
	# Configure MultiMesh properties BEFORE setting instance_count (Godot 4 requirement)
	_multimesh.transform_format = MultiMesh.TRANSFORM_3D
	_multimesh.use_colors = true

	var box := BoxMesh.new()
	box.size = Vector3(1.8, CAR_HEIGHT, 4.2)
	_multimesh.mesh = box
	_multimesh.instance_count = 300
	_multimesh.visible_instance_count = 0

	var mat := StandardMaterial3D.new()
	mat.vertex_color_use_as_albedo = true
	mat.roughness = 0.55
	_mm_instance.multimesh = _multimesh
	_mm_instance.material_override = mat
	add_child(_mm_instance)

	_dbg_instance.mesh = _dbg_mesh
	var dmat := StandardMaterial3D.new()
	dmat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	dmat.vertex_color_use_as_albedo = true
	_dbg_instance.material_override = dmat
	add_child(_dbg_instance)

func sync_from_sim(sim: TrafficSimulation) -> void:
	if sim == null:
		_multimesh.visible_instance_count = 0
		_dbg_mesh.clear_surfaces()
		return

	var count: int = sim.vehicles.size()
	if count > _multimesh.instance_count:
		_multimesh.instance_count = maxi(count + 64, _multimesh.instance_count * 2)
	_multimesh.visible_instance_count = count

	var y_center: float = ROAD_Y + CAR_HEIGHT * 0.5
	for i in range(count):
		var v: VehicleAgent = sim.vehicles[i]
		var fwd: Vector3 = Vector3(v.world_dir.x, 0.0, v.world_dir.z)
		if fwd.length_squared() < 0.0001:
			fwd = Vector3.FORWARD
		else:
			fwd = fwd.normalized()
		# Right-handed basis with +Z along travel direction and determinant +1
		var right_v: Vector3 = Vector3.UP.cross(fwd).normalized()
		var basis := Basis(right_v, Vector3.UP, fwd)
		var origin := Vector3(v.world_pos.x, y_center, v.world_pos.z)
		_multimesh.set_instance_transform(i, Transform3D(basis, origin))

		var col: Color = _state_color(v.state) if show_debug_overlay else CAR_PALETTE[v.color_seed % CAR_PALETTE.size()]
		_multimesh.set_instance_color(i, col)

	_rebuild_debug_lines(sim)

func _rebuild_debug_lines(sim: TrafficSimulation) -> void:
	_dbg_mesh.clear_surfaces()
	if not show_debug_overlay:
		return

	var has_lines: bool = false
	for v in sim.vehicles:
		if v.is_changing_lanes and v.lc_points.size() >= 2:
			has_lines = true
			break
		if not sim.vehicles.is_empty():
			has_lines = true
			break
	if not has_lines:
		return

	_dbg_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	var y_line: float = ROAD_Y + 0.14

	for v in sim.vehicles:
		# Nose heading tick so forward direction is unmistakable
		var base_p := Vector3(v.world_pos.x, y_line + 0.65, v.world_pos.z)
		var nose_p: Vector3 = base_p + v.world_dir * (v.length * 0.65)
		_add_dbg_line(base_p, nose_p, Color(1.0, 1.0, 1.0, 1.0))

		# Active smooth lane-change merge curve (bright magenta)
		if v.is_changing_lanes and v.lc_points.size() >= 2:
			var lc_col: Color = Color(1.0, 0.25, 0.85, 1.0)
			for k in range(v.lc_points.size() - 1):
				var a: Vector3 = v.lc_points[k]
				var b: Vector3 = v.lc_points[k + 1]
				_add_dbg_line(Vector3(a.x, y_line, a.z), Vector3(b.x, y_line, b.z), lc_col)

	_dbg_mesh.surface_end()

func _add_dbg_line(a: Vector3, b: Vector3, col: Color) -> void:
	_dbg_mesh.surface_set_color(col)
	_dbg_mesh.surface_add_vertex(a)
	_dbg_mesh.surface_set_color(col)
	_dbg_mesh.surface_add_vertex(b)

static func _state_color(st: VehicleAgent.DriveState) -> Color:
	match st:
		VehicleAgent.DriveState.CRUISING:
			return Color(0.22, 0.82, 1.0)
		VehicleAgent.DriveState.FOLLOWING:
			return Color(0.98, 0.86, 0.20)
		VehicleAgent.DriveState.LANE_CHANGING:
			return Color(0.96, 0.30, 0.88)
		VehicleAgent.DriveState.APPROACHING_JUNCTION:
			return Color(1.0, 0.60, 0.18)
		VehicleAgent.DriveState.YIELDING:
			return Color(1.0, 0.35, 0.15)
		VehicleAgent.DriveState.IN_JUNCTION:
			return Color(0.25, 0.96, 0.55)
		VehicleAgent.DriveState.STUCK:
			return Color(1.0, 0.10, 0.12)
	return Color(0.8, 0.8, 0.8)
