extends Node3D

@export var start_point := Vector3(-14.0, 0.05, -6.0)
@export var end_point := Vector3(14.0, 0.05, 6.0)
@export var placement_mode: BezierPlacement.PlacementMode = BezierPlacement.PlacementMode.S_CURVE
@export var bend_offset: float = 7.0
@export var road_pattern: String = "FFFFBBB"
@export var lane_width: float = 3.5
@export var curve_samples: int = 36
@export var show_lane_lines: bool = true
@export var show_handles: bool = true

var _line_mesh := ImmediateMesh.new()
var _mesh_instance := MeshInstance3D.new()
var _camera := Camera3D.new()
var _cam_yaw: float = 0.0
var _cam_pitch: float = -0.75
var _cam_distance: float = 34.0

func _ready() -> void:
	_setup_lighting_and_ground()
	_setup_camera()

	_mesh_instance.mesh = _line_mesh
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	_mesh_instance.material_override = mat
	add_child(_mesh_instance)

	rebuild_and_log()

func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseMotion and (event.button_mask & MOUSE_BUTTON_MASK_RIGHT) != 0:
		_cam_yaw -= event.relative.x * 0.006
		_cam_pitch = clamp(_cam_pitch - event.relative.y * 0.006, -1.48, -0.1)
		_update_camera_transform()
	elif event is InputEventMouseButton:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP and event.pressed:
			_cam_distance = max(6.0, _cam_distance - 2.0)
			_update_camera_transform()
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN and event.pressed:
			_cam_distance = min(100.0, _cam_distance + 2.0)
			_update_camera_transform()
	elif event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_1:
				placement_mode = BezierPlacement.PlacementMode.STRAIGHT
				rebuild_and_log()
			KEY_2:
				placement_mode = BezierPlacement.PlacementMode.CURVE
				rebuild_and_log()
			KEY_3:
				placement_mode = BezierPlacement.PlacementMode.S_CURVE
				rebuild_and_log()
			KEY_R:
				rebuild_and_log()

func _process(delta: float) -> void:
	var move_dir := Vector3.ZERO
	if Input.is_key_pressed(KEY_W) or Input.is_key_pressed(KEY_UP):
		move_dir.z -= 1.0
	if Input.is_key_pressed(KEY_S) or Input.is_key_pressed(KEY_DOWN):
		move_dir.z += 1.0
	if Input.is_key_pressed(KEY_A) or Input.is_key_pressed(KEY_LEFT):
		move_dir.x -= 1.0
	if Input.is_key_pressed(KEY_D) or Input.is_key_pressed(KEY_RIGHT):
		move_dir.x += 1.0

	if move_dir != Vector3.ZERO:
		move_dir = move_dir.normalized()
		var forward := Vector3(-sin(_cam_yaw), 0.0, -cos(_cam_yaw))
		var right := Vector3(cos(_cam_yaw), 0.0, -sin(_cam_yaw))
		_camera.position += (right * move_dir.x + forward * (-move_dir.z)) * 20.0 * delta
		_update_camera_transform(false)

func _setup_lighting_and_ground() -> void:
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-55.0, 35.0, 0.0)
	add_child(light)

	var ground := MeshInstance3D.new()
	var plane := PlaneMesh.new()
	plane.size = Vector2(140.0, 140.0)
	ground.mesh = plane
	var ground_mat := StandardMaterial3D.new()
	ground_mat.albedo_color = Color(0.13, 0.15, 0.18)
	ground.material_override = ground_mat
	add_child(ground)

func _setup_camera() -> void:
	_camera.current = true
	add_child(_camera)
	_update_camera_transform()

func _update_camera_transform(reposition: bool = true) -> void:
	var target := _camera.global_position + (-_camera.global_transform.basis.z * _cam_distance) if not reposition else Vector3.ZERO
	if reposition:
		var offset := Vector3(
			cos(_cam_pitch) * sin(_cam_yaw),
			-sin(_cam_pitch),
			cos(_cam_pitch) * cos(_cam_yaw)
		) * _cam_distance
		_camera.global_position = target + offset
	_camera.look_at(target, Vector3.UP)

func rebuild_and_log() -> void:
	var road_type := RoadType.from_pattern(road_pattern, lane_width)
	var ctrl := BezierPlacement.build_control_points(start_point, end_point, placement_mode, bend_offset)
	var p0: Vector3 = ctrl["p0"]
	var p1: Vector3 = ctrl["p1"]
	var p2: Vector3 = ctrl["p2"]
	var p3: Vector3 = ctrl["p3"]

	_line_mesh.clear_surfaces()
	_line_mesh.surface_begin(Mesh.PRIMITIVE_LINES)

	# Ground reference grid
	var grid_col := Color(0.22, 0.25, 0.30, 1.0)
	for i in range(-40, 45, 5):
		var fi := float(i)
		_add_line(Vector3(fi, 0.01, -40.0), Vector3(fi, 0.01, 40.0), grid_col)
		_add_line(Vector3(-40.0, 0.01, fi), Vector3(40.0, 0.01, fi), grid_col)

	# Road outer edges
	var half_w := road_type.total_width * 0.5
	var left_edge := BezierPlacement.offset_curve_points(p0, p1, p2, p3, -half_w, curve_samples)
	var right_edge := BezierPlacement.offset_curve_points(p0, p1, p2, p3, half_w, curve_samples)
	var edge_col := Color(0.95, 0.95, 0.95, 1.0)
	for i in range(curve_samples):
		_add_line(left_edge[i], left_edge[i + 1], edge_col)
		_add_line(right_edge[i], right_edge[i + 1], edge_col)

	# Centerline (0.0m)
	var center_pts := Bezier4.sample_points(p0, p1, p2, p3, curve_samples)
	var center_col := Color(1.0, 0.85, 0.2, 1.0)
	for i in range(curve_samples):
		_add_line(center_pts[i], center_pts[i + 1], center_col)

	# Individual lanes (cyan = Forward, orange/red = Backward)
	if show_lane_lines:
		for lane in road_type.lanes:
			var lane_pts := BezierPlacement.offset_curve_points(p0, p1, p2, p3, lane.lateral_offset, curve_samples)
			var col := Color(0.2, 0.85, 1.0, 1.0) if lane.direction == LaneDef.Direction.FORWARD else Color(1.0, 0.38, 0.25, 1.0)
			for i in range(curve_samples):
				_add_line(lane_pts[i], lane_pts[i + 1], col)

	# Control points and handles
	if show_handles:
		var handle_col := Color(1.0, 0.7, 0.1, 1.0)
		_add_line(p0, p1, handle_col)
		_add_line(p3, p2, handle_col)
		_add_cross(p0, 0.6, Color(0.2, 1.0, 0.4, 1.0))
		_add_cross(p3, 0.6, Color(1.0, 0.3, 0.3, 1.0))
		_add_cross(p1, 0.4, handle_col)
		_add_cross(p2, 0.4, handle_col)

	_line_mesh.surface_end()

	# Terminal debug summary
	print("[ROAD TEST] Mode=", _mode_name(placement_mode), " Pattern=", road_type.pattern, " TotalWidth=", road_type.total_width, "m Lanes=", road_type.lanes.size())
	for lane in road_type.lanes:
		print("   Lane ", lane.index, " dir=", lane.direction_label(), " offset=", snappedf(lane.lateral_offset, 0.01), "m width=", lane.width, "m")

func _mode_name(m: BezierPlacement.PlacementMode) -> String:
	match m:
		BezierPlacement.PlacementMode.STRAIGHT:
			return "STRAIGHT"
		BezierPlacement.PlacementMode.CURVE:
			return "CURVE"
		BezierPlacement.PlacementMode.S_CURVE:
			return "S_CURVE"
	return "UNKNOWN"

func _add_line(a: Vector3, b: Vector3, color: Color) -> void:
	_line_mesh.surface_set_color(color)
	_line_mesh.surface_add_vertex(a)
	_line_mesh.surface_set_color(color)
	_line_mesh.surface_add_vertex(b)

func _add_cross(center: Vector3, size: float, color: Color) -> void:
	_add_line(center - Vector3(size, 0.0, 0.0), center + Vector3(size, 0.0, 0.0), color)
	_add_line(center - Vector3(0.0, 0.0, size), center + Vector3(0.0, 0.0, size), color)
