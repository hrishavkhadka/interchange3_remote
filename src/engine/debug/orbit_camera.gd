class_name OrbitCamera
extends Node3D

@export var pan_speed: float = 1.0
@export var orbit_speed: float = 0.005
@export var zoom_factor: float = 1.15
@export var min_distance: float = 8.0
@export var max_distance: float = 800.0

const KEY_PAN_SPEED: float = 80.0
const KEY_ROTATE_SPEED: float = 1.6
const KEY_ZOOM_SPEED: float = 2.0

var _pivot := Vector3.ZERO
var _yaw := 0.6
var _pitch := -0.9
var _distance := 120.0
# A diagnostic fit may need to zoom beyond the normal gameplay limit. Keep
# that temporary runtime allowance separate from the exported camera setting.
var _focus_distance_limit := 0.0

var _panning := false

@onready var _camera: Camera3D = $Camera3D

func _ready() -> void:
	_apply()

func _process(delta: float) -> void:
	if _camera == null:
		return

	# Skip keyboard camera controls while typing in any text box or SpinBox.
	if _is_text_input_focused():
		return

	# Skip all keyboard camera controls while any modifier is held. That
	# leaves Ctrl+S, Ctrl+O, Shift+X, and similar combos for other systems.
	if Input.is_key_pressed(KEY_CTRL) or Input.is_key_pressed(KEY_SHIFT) or Input.is_key_pressed(KEY_ALT):
		return

	var fwd: Vector3 = -_camera.global_transform.basis.z
	fwd.y = 0.0
	if fwd.length_squared() > 0.0001:
		fwd = fwd.normalized()
	var right: Vector3 = _camera.global_transform.basis.x
	right.y = 0.0
	if right.length_squared() > 0.0001:
		right = right.normalized()

	var pan := Vector3.ZERO
	if Input.is_key_pressed(KEY_W):
		pan += fwd
	if Input.is_key_pressed(KEY_S):
		pan -= fwd
	if Input.is_key_pressed(KEY_A):
		pan -= right
	if Input.is_key_pressed(KEY_D):
		pan += right
	if pan.length_squared() > 0.0001:
		_pivot += pan.normalized() * KEY_PAN_SPEED * delta
		_apply()

	var yaw_delta := 0.0
	if Input.is_key_pressed(KEY_Q):
		yaw_delta -= KEY_ROTATE_SPEED * delta
	if Input.is_key_pressed(KEY_E):
		yaw_delta += KEY_ROTATE_SPEED * delta

	var pitch_delta := 0.0
	if Input.is_key_pressed(KEY_R):
		pitch_delta -= KEY_ROTATE_SPEED * delta
	if Input.is_key_pressed(KEY_F):
		pitch_delta += KEY_ROTATE_SPEED * delta

	if yaw_delta != 0.0 or pitch_delta != 0.0:
		_yaw += yaw_delta
		_pitch = clampf(_pitch + pitch_delta, -1.5, -0.1)
		_apply()

	var zoom_dir := 0.0
	if Input.is_key_pressed(KEY_T):
		zoom_dir -= 1.0
	if Input.is_key_pressed(KEY_G):
		zoom_dir += 1.0
	if zoom_dir != 0.0:
		var factor: float = 1.0 + KEY_ZOOM_SPEED * delta * zoom_dir
		_distance = clampf(_distance * factor, min_distance, _effective_max_distance())
		_apply()


func _is_text_input_focused() -> bool:
	var vp: Viewport = get_viewport()
	if vp == null:
		return false
	var focus_owner: Control = vp.gui_get_focus_owner()
	return focus_owner != null and (focus_owner is LineEdit or focus_owner is TextEdit)

func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		match mb.button_index:
			MOUSE_BUTTON_MIDDLE:
				_panning = mb.pressed
			MOUSE_BUTTON_WHEEL_UP:
				if mb.pressed:
					_distance = clampf(_distance / zoom_factor, min_distance, _effective_max_distance())
					_apply()
			MOUSE_BUTTON_WHEEL_DOWN:
				if mb.pressed:
					_distance = clampf(_distance * zoom_factor, min_distance, _effective_max_distance())
					_apply()
	elif event is InputEventMouseMotion:
		var mm := event as InputEventMouseMotion
		if _panning:
			var right: Vector3 = _camera.global_transform.basis.x
			var forward: Vector3 = -_camera.global_transform.basis.z
			forward.y = 0.0
			forward = forward.normalized()
			var move: Vector3 = (-right * mm.relative.x + forward * mm.relative.y) * _distance * 0.001 * pan_speed
			_pivot += move
			_apply()

func _apply() -> void:
	if _camera == null:
		return
	var offset := Vector3(
		cos(_pitch) * sin(_yaw),
		-sin(_pitch),
		cos(_pitch) * cos(_yaw)
	) * _distance
	_camera.global_position = _pivot + offset
	_camera.look_at(_pivot, Vector3.UP)


## Frames a world-space bounds box while preserving the current orbit yaw/pitch.
## Returns the applied distance and whether the fit needed a temporary zoom-out allowance.
func focus_on_bounds(bounds: AABB, padding: float = 1.25) -> Dictionary:
	if not _is_finite_vector3(bounds.position) or not _is_finite_vector3(bounds.size) \
			or bounds.size.x < 0.0 or bounds.size.y < 0.0 or bounds.size.z < 0.0 \
			or bounds.size.length_squared() <= 0.000001:
		return {"valid": false, "reason": "bounds_are_empty_or_invalid"}
	if is_nan(padding) or is_inf(padding) or padding < 1.0:
		return {"valid": false, "reason": "padding_must_be_finite_and_at_least_one"}
	if _camera == null:
		return {"valid": false, "reason": "orbit_camera_has_no_camera3d"}
	var center: Vector3 = bounds.position + bounds.size * 0.5
	var radius: float = maxf(bounds.size.length() * 0.5, min_distance * 0.5)
	if _camera.projection == Camera3D.PROJECTION_ORTHOGONAL:
		var viewport_size: Vector2 = _camera.get_viewport().get_visible_rect().size
		var aspect: float = maxf(viewport_size.x / maxf(1.0, viewport_size.y), 0.1)
		# The world-space bounding sphere is independent of the current orbit
		# orientation, so its diameter safely fits both viewport dimensions.
		var required_orthographic_size: float = radius * 2.0 * padding / minf(1.0, aspect)
		_camera.size = maxf(required_orthographic_size, 1.0)
		var required_orbit_distance: float = maxf(radius * 2.2, min_distance)
		_focus_distance_limit = maxf(_focus_distance_limit, required_orbit_distance)
		_distance = clampf(required_orbit_distance, min_distance, _effective_max_distance())
		_pivot = center
		_apply()
		return {
			"valid": true,
			"bounds_center": center,
			"bounds_size": bounds.size,
			"applied_distance": _distance,
			"distance_was_clamped": false,
			"distance_limit_expanded": _focus_distance_limit > max_distance,
			"effective_max_distance": _effective_max_distance(),
			"projection": "orthogonal",
		}
	var viewport_size: Vector2 = _camera.get_viewport().get_visible_rect().size
	var aspect_ratio: float = maxf(viewport_size.x / maxf(viewport_size.y, 1.0), 0.1)
	var vertical_half_fov: float = deg_to_rad(_camera.fov) * 0.5
	var horizontal_half_fov: float = atan(tan(vertical_half_fov) * aspect_ratio)
	var limiting_half_fov: float = minf(vertical_half_fov, horizontal_half_fov)
	var required_distance: float = radius / maxf(sin(limiting_half_fov), 0.01) * padding
	_focus_distance_limit = maxf(_focus_distance_limit, required_distance)
	var applied_distance: float = clampf(required_distance, min_distance, _effective_max_distance())
	_pivot = center
	_distance = applied_distance
	_apply()
	return {
		"valid": true,
		"bounds_center": center,
		"bounds_size": bounds.size,
		"required_distance": required_distance,
		"applied_distance": applied_distance,
		"distance_was_clamped": absf(applied_distance - required_distance) > 0.001,
		"distance_limit_expanded": _focus_distance_limit > max_distance,
		"effective_max_distance": _effective_max_distance(),
		"projection": "perspective",
	}


func _effective_max_distance() -> float:
	return maxf(max_distance, _focus_distance_limit)


static func _is_finite_vector3(value: Vector3) -> bool:
	return not is_nan(value.x) and not is_inf(value.x) \
			and not is_nan(value.y) and not is_inf(value.y) \
			and not is_nan(value.z) and not is_inf(value.z)
