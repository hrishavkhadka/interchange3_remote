extends Node3D

@export var p0 := Vector3(-12.0, 0.05, -4.0)
@export var p1 := Vector3(-4.0, 0.05, -12.0)
@export var p2 := Vector3(4.0, 0.05, 12.0)
@export var p3 := Vector3(12.0, 0.05, 4.0)
@export var curve_samples: int = 40
@export var show_tangents: bool = true

var _line_mesh := ImmediateMesh.new()
var _mesh_instance := MeshInstance3D.new()
var _camera := Camera3D.new()
var _cam_yaw: float = 0.0
var _cam_pitch: float = -0.65
var _cam_distance: float = 28.0

func _ready() -> void:
	_setup_environment()
	_setup_camera()
	_mesh_instance.mesh = _line_mesh
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	_mesh_instance.material_override = mat
	add_child(_mesh_instance)

	_rebuild_debug_geometry()
	_log_debug_summary()

func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseMotion and (event.button_mask & MOUSE_BUTTON_MASK_RIGHT) != 0:
		_cam_yaw -= event.relative.x * 0.006
		_cam_pitch = clamp(_cam_pitch - event.relative.y * 0.006, -1.45, -0.1)
		_update_camera_transform()
	elif event is InputEventMouseButton:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP and event.pressed:
			_cam_distance = max(6.0, _cam_distance - 2.0)
			_update_camera_transform()
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN and event.pressed:
			_cam_distance = min(90.0, _cam_distance + 2.0)
			_update_camera_transform()
	elif event is InputEventKey and event.pressed and not event.echo:
		if event.keycode == KEY_R:
			_rebuild_debug_geometry()
			_log_debug_summary()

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
		var pan := (right * move_dir.x + forward * (-move_dir.z)) * 18.0 * delta
		_camera.position += pan
		_update_camera_transform(false)

func _setup_environment() -> void:
	var light := DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-55.0, 35.0, 0.0)
	add_child(light)

	var ground := MeshInstance3D.new()
	var plane := PlaneMesh.new()
	plane.size = Vector2(120.0, 120.0)
	ground.mesh = plane
	var ground_mat := StandardMaterial3D.new()
	ground_mat.albedo_color = Color(0.14, 0.16, 0.19)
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

func _rebuild_debug_geometry() -> void:
	_line_mesh.clear_surfaces()
	_line_mesh.surface_begin(Mesh.PRIMITIVE_LINES)

	# 1. Ground grid (every 5m)
	var grid_color := Color(0.24, 0.28, 0.33, 1.0)
	for i in range(-40, 45, 5):
		var fi := float(i)
		_add_line(Vector3(fi, 0.01, -40.0), Vector3(fi, 0.01, 40.0), grid_color)
		_add_line(Vector3(-40.0, 0.01, fi), Vector3(40.0, 0.01, fi), grid_color)

	# 2. Handle lines (P0->P1 and P3->P2)
	var handle_color := Color(1.0, 0.75, 0.15, 1.0)
	_add_line(p0, p1, handle_color)
	_add_line(p3, p2, handle_color)

	# 3. Handle / anchor crosses
	_add_cross(p0, 0.6, Color(0.2, 1.0, 0.4, 1.0))
	_add_cross(p3, 0.6, Color(1.0, 0.3, 0.3, 1.0))
	_add_cross(p1, 0.4, handle_color)
	_add_cross(p2, 0.4, handle_color)

	# 4. Bezier curve
	var pts := Bezier4.sample_points(p0, p1, p2, p3, curve_samples)
	var curve_color := Color(0.25, 0.85, 1.0, 1.0)
	for i in range(pts.size() - 1):
		_add_line(pts[i], pts[i + 1], curve_color)

	# 5. Sampled unit tangents
	if show_tangents:
		var tan_color := Color(0.95, 0.45, 1.0, 1.0)
		for step in range(1, 10):
			var t := float(step) / 10.0
			var pt := Bezier4.eval_point(p0, p1, p2, p3, t)
			var tan := Bezier4.eval_unit_tangent(p0, p1, p2, p3, t) * 1.5
			_add_line(pt, pt + tan, tan_color)

	_line_mesh.surface_end()

func _add_line(a: Vector3, b: Vector3, color: Color) -> void:
	_line_mesh.surface_set_color(color)
	_line_mesh.surface_add_vertex(a)
	_line_mesh.surface_set_color(color)
	_line_mesh.surface_add_vertex(b)

func _add_cross(center: Vector3, size: float, color: Color) -> void:
	_add_line(center - Vector3(size, 0.0, 0.0), center + Vector3(size, 0.0, 0.0), color)
	_add_line(center - Vector3(0.0, 0.0, size), center + Vector3(0.0, 0.0, size), color)

func _log_debug_summary() -> void:
	var mid := Bezier4.eval_point(p0, p1, p2, p3, 0.5)
	var mid_tan := Bezier4.eval_unit_tangent(p0, p1, p2, p3, 0.5)
	print("[DEBUG] Bezier4 P0=", p0, " P1=", p1, " P2=", p2, " P3=", p3)
	print("[DEBUG] Midpoint t=0.5 -> pos=", mid, " unit_tangent=", mid_tan)
