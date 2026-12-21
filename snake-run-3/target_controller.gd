extends CharacterBody3D
## First-person controller for the ball that the snakes follow.

@export_range(0.5, 15.0, 0.1) var move_speed := 5.0
@export_range(1.0, 25.0, 0.1) var sprint_speed := 8.0
@export_range(0.1, 10.0, 0.1) var jump_velocity := 4.5
@export_range(0.0005, 0.01, 0.0001) var mouse_sensitivity := 0.0025
@export_range(1.0, 40.0, 0.5) var ground_acceleration := 20.0
@export_range(1.0, 20.0, 0.5) var air_acceleration := 6.0
@export var arena_x_limit := 13.0
@export var arena_z_limit := 19.0

@onready var camera: Camera3D = $Camera3D

var _camera_pitch := 0.0
var _navigation_height := 0.85


func _ready() -> void:
	_navigation_height = global_position.y
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and event.keycode == KEY_ESCAPE:
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
		return
	if event is InputEventMouseButton and event.pressed and Input.mouse_mode == Input.MOUSE_MODE_VISIBLE:
		Input.mouse_mode = Input.MOUSE_MODE_CAPTURED
		return
	if event is InputEventMouseMotion and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		rotate_y(-event.relative.x * mouse_sensitivity)
		_camera_pitch = clampf(_camera_pitch - event.relative.y * mouse_sensitivity, deg_to_rad(-85.0), deg_to_rad(85.0))
		camera.rotation.x = _camera_pitch


func _physics_process(delta: float) -> void:
	var input_2d := Vector2.ZERO
	input_2d.x = float(Input.is_key_pressed(KEY_D)) - float(Input.is_key_pressed(KEY_A))
	input_2d.y = float(Input.is_key_pressed(KEY_S)) - float(Input.is_key_pressed(KEY_W))
	input_2d = input_2d.limit_length(1.0)
	var local_direction := Vector3(input_2d.x, 0.0, input_2d.y)
	var direction := (global_transform.basis * local_direction).normalized()
	var current_speed := sprint_speed if Input.is_key_pressed(KEY_SHIFT) else move_speed
	var target_horizontal_velocity := direction * current_speed
	var acceleration := ground_acceleration if is_on_floor() else air_acceleration
	var horizontal_velocity := Vector3(velocity.x, 0.0, velocity.z)
	horizontal_velocity = horizontal_velocity.move_toward(target_horizontal_velocity, acceleration * delta)
	velocity.x = horizontal_velocity.x
	velocity.z = horizontal_velocity.z

	if is_on_floor():
		if Input.is_key_pressed(KEY_SPACE):
			velocity.y = jump_velocity
	else:
		velocity.y -= float(ProjectSettings.get_setting("physics/3d/default_gravity")) * delta

	move_and_slide()
	var bounded_position := global_position
	bounded_position.x = clampf(bounded_position.x, -arena_x_limit, arena_x_limit)
	bounded_position.z = clampf(bounded_position.z, -arena_z_limit, arena_z_limit)
	global_position = bounded_position


func get_navigation_target_position() -> Vector3:
	var target := global_position
	target.y = _navigation_height
	return target
