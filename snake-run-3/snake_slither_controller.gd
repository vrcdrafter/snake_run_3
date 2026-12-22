extends Node3D
## Head-directed locomotion with active thrust and a travelling body wave.

@export var target_path: NodePath = ^"../Target"
@export var navigation_goal_offset := Vector3.ZERO
@export_range(0.5, 3.0, 0.05) var speed_multiplier := 1.0
@export_range(0.1, 8.0, 0.1) var head_speed := 3.6
@export_range(0.1, 20.0, 0.1) var head_steering_gain := 3.5
@export_range(0.1, 30.0, 0.1) var head_acceleration_limit := 18.0
@export_range(0.1, 20.0, 0.1) var braking_acceleration := 6.0
@export_range(0.0, 5.0, 0.05) var stop_radius := 0.75
@export_range(0.1, 8.0, 0.1) var stop_fade_distance := 2.0

@export_group("Arrival Attack")
@export var enable_arrival_attack := true
@export_enum("Magnetic pile:0", "Orbit:1", "Neighbor wave (experimental):2") var arrival_behavior := 0
@export_range(0.5, 4.0, 0.05) var wrap_trigger_distance := 1.5
@export_range(1.5, 20.0, 0.1) var attack_release_distance := 4.0
@export_range(0.4, 2.0, 0.05) var wrap_radius := 0.7
@export_range(0.1, 4.0, 0.05) var wrap_angular_speed := 1.8
@export_enum("Automatic:0", "Counterclockwise:1", "Clockwise:-1") var wrap_direction := 0
@export_range(0.1, 3.0, 0.05) var magnetic_pick_interval := 0.35
@export_range(1, 5, 1) var magnetic_segments_per_pick := 2
@export_range(1, 9, 2) var magnetic_initial_cluster_size := 5
@export_range(0.1, 10.0, 0.1) var magnetic_attraction := 3.6
@export_range(0.1, 10.0, 0.1) var magnetic_damping := 4.0
@export_range(0.1, 30.0, 0.1) var magnetic_max_acceleration := 24.0
@export_range(0.1, 8.0, 0.1) var magnetic_max_speed := 3.6
@export_range(0.05, 1.5, 0.05) var magnetic_target_spread := 0.35
@export_range(0.1, 1.5, 0.05) var magnetic_target_height := 0.7
@export_range(0.0, 3.0, 0.05) var pile_pull_strength := 1.0

@export_range(0.0, 25.0, 0.1) var segment_acceleration := 6.0
@export_range(0.1, 3.0, 0.05) var tail_drive_multiplier := 1.15
@export_range(0.0, 1.0, 0.01) var thrust_wave_amount := 0.15

@export_range(0.1, 10.0, 0.1) var wave_frequency := 3.3
@export_range(0.1, 3.0, 0.05) var wave_number := 0.9
@export_range(0.0, 2.0, 0.05) var wave_amplitude := 0.65
@export_range(0.0, 10.0, 0.1) var alignment_strength := 3.5
@export_range(0.0, 5.0, 0.05) var alignment_damping := 0.8
@export_range(0.05, 10.0, 0.05) var alignment_torque_limit := 2.5
@export_range(0.0, 10.0, 0.1) var roll_strength := 3.0
@export_range(0.0, 5.0, 0.05) var roll_damping := 1.5

@export_range(0.0, 5.0, 0.05) var body_linear_damp := 1.0
@export_range(0.0, 5.0, 0.05) var body_angular_damp := 0.9

@onready var simulator: PhysicalBoneSimulator3D = $snake_export/Skeleton3D/PhysicalBoneSimulator3D

var _target: Node3D
var _bones: Array[PhysicalBone3D] = []
var _collision_shapes: Array[CollisionShape3D] = []
var _bone_local_test := false
var _elapsed := 0.0
var _last_heading := Vector3.FORWARD
var _is_wrapping := false
var _wrap_angle := 0.0
var _active_wrap_direction := 1
var _is_piling := false
var _magnetic_pick_timer := 0.0
var _magnetized_segments: Array[int] = []
var _magnetic_wave_front: Array[int] = []
var _magnetic_wave_stage_elapsed := 0.0
var _magnetic_wave_center_index := -1
var _magnetic_wave_start_angle := 0.0
var _magnetic_offsets: Dictionary = {}
var _random := RandomNumberGenerator.new()

const MAGNETIC_WAVE_ARRIVAL_DISTANCE := 0.4
const NEIGHBOR_WAVE_STAGE_DELAY := 0.25
const NEIGHBOR_WAVE_TARGET_RADIUS := 0.64
const NEIGHBOR_WAVE_ANGLE_STEP := 0.77
const NEIGHBOR_WAVE_VERTICAL_CLEARANCE := 0.05
const NEIGHBOR_WAVE_PULL_MULTIPLIER := 20.0
const NEIGHBOR_WAVE_FOLLOW_PULL_MULTIPLIER := 12.0
const NEIGHBOR_WAVE_ALIGNMENT_MULTIPLIER := 2.0
const NEIGHBOR_WAVE_ROLL_ALIGNMENT_STRENGTH := 4.0


func get_navigation_goal_position(target_position: Vector3) -> Vector3:
	return target_position + navigation_goal_offset


func update_arrival_attack(delta: float) -> void:
	if _target == null or _bones.is_empty():
		return
	var head := _bones[0]
	var to_target := _target.global_position - head.global_position
	to_target.y = 0.0
	var player_distance := to_target.length()
	var release_distance := maxf(attack_release_distance, wrap_trigger_distance + 0.1)
	if (_is_wrapping or _is_piling) and player_distance >= release_distance:
		_reset_arrival_attack()
	if enable_arrival_attack and not _is_wrapping and not _is_piling and player_distance <= wrap_trigger_distance:
		if arrival_behavior == 1:
			_is_wrapping = true
			_wrap_angle = atan2(head.global_position.z - _target.global_position.z, head.global_position.x - _target.global_position.x)
		else:
			_begin_magnetic_pile()

	if _is_wrapping:
		_wrap_angle += float(_active_wrap_direction) * wrap_angular_speed * delta
	if _is_piling and arrival_behavior == 0 and _magnetized_segments.size() < _bones.size() - 1:
		_magnetic_pick_timer -= delta
		if _magnetic_pick_timer <= 0.0:
			for _pick in magnetic_segments_per_pick:
				if not _select_magnetic_segment():
					break
			_magnetic_pick_timer = magnetic_pick_interval * _random.randf_range(0.8, 1.2)
	elif _is_piling and arrival_behavior == 2:
		_advance_magnetic_wave(delta)


func _reset_arrival_attack() -> void:
	_is_wrapping = false
	_is_piling = false
	_wrap_angle = 0.0
	_magnetic_pick_timer = 0.0
	_magnetized_segments.clear()
	_magnetic_wave_front.clear()
	_magnetic_wave_stage_elapsed = 0.0
	_magnetic_wave_center_index = -1
	_magnetic_wave_start_angle = 0.0
	_magnetic_offsets.clear()


func get_arrival_goal_position(base_position: Vector3) -> Vector3:
	if not _is_wrapping:
		return base_position
	return base_position + Vector3(cos(_wrap_angle), 0.0, sin(_wrap_angle)) * wrap_radius


func get_arrival_goal_velocity() -> Vector3:
	if not _is_wrapping:
		return Vector3.ZERO
	var tangent := Vector3(-sin(_wrap_angle), 0.0, cos(_wrap_angle)) * float(_active_wrap_direction)
	return tangent * wrap_radius * wrap_angular_speed


func is_magnetic_piling() -> bool:
	return _is_piling


func apply_magnetic_pull_for_bone(bone: PhysicalBone3D) -> void:
	var index := _bones.find(bone)
	if index >= 0:
		_apply_magnetic_pull(index, bone)


func _ready() -> void:
	_target = get_node_or_null(target_path) as Node3D
	if _target == null:
		push_warning("SnakeSlitherController: target_path does not point to a Node3D: %s" % target_path)

	_random.randomize()
	if arrival_behavior == 1:
		if wrap_direction == 0:
			var clockwise_count := get_tree().get_nodes_in_group("wrap_clockwise_snakes").size()
			var counterclockwise_count := get_tree().get_nodes_in_group("wrap_counterclockwise_snakes").size()
			if clockwise_count < counterclockwise_count:
				_active_wrap_direction = -1
			elif counterclockwise_count < clockwise_count:
				_active_wrap_direction = 1
			else:
				_active_wrap_direction = -1 if get_instance_id() % 2 == 0 else 1
		else:
			_active_wrap_direction = wrap_direction
		if _active_wrap_direction < 0:
			add_to_group("wrap_clockwise_snakes")
		else:
			add_to_group("wrap_counterclockwise_snakes")

	for child in simulator.get_children():
		if child is PhysicalBone3D:
			var bone := child as PhysicalBone3D
			if bone.has_method("is_bone_local_drive_test") and bool(bone.call("is_bone_local_drive_test")):
				_bone_local_test = true
			bone.can_sleep = false
			bone.linear_damp = body_linear_damp
			bone.angular_damp = body_angular_damp
			if bone.has_method("set_speed_multiplier"):
				bone.call("set_speed_multiplier", speed_multiplier)
			_bones.append(bone)

	_bones.sort_custom(func(a, b):
		return a.get_bone_id() < b.get_bone_id()
	)
	for bone in _bones:
		_collision_shapes.append(bone.get_node_or_null("CollisionShape3D") as CollisionShape3D)

	if _bones.is_empty():
		push_error("SnakeSlitherController: no PhysicalBone3D children found")
		set_physics_process(false)
		return

	simulator.physical_bones_start_simulation()
	if _bone_local_test:
		set_physics_process(false)


func _physics_process(delta: float) -> void:
	if _target == null or _bones.is_empty():
		return

	update_arrival_attack(delta)
	var head := _bones[0]
	var target_position := get_arrival_goal_position(_target.global_position)
	var to_target := target_position - head.global_position
	to_target.y = 0.0

	var target_distance := to_target.length()
	if target_distance > 0.0001:
		_last_heading = to_target / target_distance

	_elapsed += delta
	var active_stop_radius := 0.0 if _is_wrapping else stop_radius
	var distance_to_move := maxf(target_distance - active_stop_radius, 0.0)
	var drive_amount := clampf(distance_to_move / stop_fade_distance, 0.0, 1.0)
	if _is_wrapping:
		# The orbit goal keeps moving, so preserve enough thrust for the body to follow it.
		drive_amount = maxf(drive_amount, 0.2)
	elif _is_piling:
		drive_amount = 0.0
	var scaled_head_speed := head_speed * speed_multiplier
	var desired_speed := minf(scaled_head_speed, sqrt(2.0 * braking_acceleration * speed_multiplier * distance_to_move))
	var desired_velocity := _last_heading * desired_speed
	if _is_wrapping:
		# Track the moving orbit directly, even when the head is already close to its waypoint.
		desired_velocity += get_arrival_goal_velocity()
	var head_velocity := head.linear_velocity
	head_velocity.y = 0.0
	var steering_acceleration := (desired_velocity - head_velocity) * head_steering_gain * speed_multiplier
	steering_acceleration = steering_acceleration.limit_length(head_acceleration_limit * speed_multiplier)
	PhysicsServer3D.body_apply_central_force(head.get_rid(), steering_acceleration * head.mass)

	var distance_along_body := 0.0
	for index in _bones.size():
		var bone := _bones[index]
		if index > 0:
			distance_along_body += bone.global_position.distance_to(_bones[index - 1].global_position)

		var tangent := _segment_tangent(index)
		var phase := _elapsed * wave_frequency - distance_along_body * wave_number
		var desired_axis := tangent
		if index > 0:
			var side := Vector3.UP.cross(tangent)
			if side.length_squared() > 0.0001:
				side = side.normalized()
				var wave_slope := wave_amplitude * wave_number * cos(phase) * drive_amount
				desired_axis = (tangent + side * wave_slope).normalized()
		if _is_piling and arrival_behavior == 2 and _magnetic_offsets.has(index):
			desired_axis = _neighbor_wave_tangent(index)

		_apply_axis_alignment(index, bone, desired_axis)
		if _is_piling:
			_apply_magnetic_pull(index, bone)
		else:
			_apply_segment_drive(index, bone, tangent, phase, drive_amount)


func _begin_magnetic_pile() -> void:
	_is_piling = true
	_magnetic_pick_timer = magnetic_pick_interval
	var middle_start := maxi(1, int(float(_bones.size()) * 0.35))
	var middle_end := mini(_bones.size(), int(ceil(float(_bones.size()) * 0.65)))
	var center_index := _random.randi_range(middle_start, middle_end - 1)
	if arrival_behavior == 2:
		_magnetic_wave_stage_elapsed = 0.0
		_magnetic_wave_center_index = center_index
		var from_target := _bones[center_index].global_position - _target.global_position
		from_target.y = 0.0
		if from_target.length_squared() < 0.0001:
			from_target = -_last_heading
		_magnetic_wave_start_angle = atan2(from_target.z, from_target.x)
		_magnetic_wave_front = [center_index]
		_magnetize_segment(center_index)
		return

	var cluster_start := center_index - int(magnetic_initial_cluster_size / 2)
	for index in range(cluster_start, cluster_start + magnetic_initial_cluster_size):
		_magnetize_segment(index)


func _advance_magnetic_wave(delta: float) -> void:
	if _magnetic_wave_front.is_empty():
		return

	var front_arrived := true
	for index in _magnetic_wave_front:
		if not _magnetic_segment_has_arrived(index):
			front_arrived = false
			break
	if not front_arrived:
		# Let the center anchor reach the player first. After that, keep the
		# neighbor wave advancing even if physics prevents a pair from settling.
		if _magnetized_segments.size() == 1:
			return
		_magnetic_wave_stage_elapsed += delta
		if _magnetic_wave_stage_elapsed < NEIGHBOR_WAVE_STAGE_DELAY:
			return

	var next_front: Array[int] = []
	for index in _magnetic_wave_front:
		var neighbors: Array[int] = [index - 1, index + 1]
		for neighbor in neighbors:
			if neighbor <= 0 or neighbor >= _bones.size() or _magnetized_segments.has(neighbor):
				continue
			_magnetize_segment(neighbor)
			if _magnetic_offsets.has(neighbor):
				next_front.append(neighbor)
	_magnetic_wave_front = next_front
	_magnetic_wave_stage_elapsed = 0.0


func _magnetic_segment_has_arrived(index: int) -> bool:
	if not _magnetic_offsets.has(index):
		return false

	var goal: Vector3 = _target.global_position + _magnetic_offsets[index]
	var bone := _bones[index]
	return bone.global_position.distance_squared_to(goal) <= MAGNETIC_WAVE_ARRIVAL_DISTANCE * MAGNETIC_WAVE_ARRIVAL_DISTANCE


func _neighbor_wave_tangent(index: int) -> Vector3:
	var angle := _magnetic_wave_start_angle + float(index - _magnetic_wave_center_index) * NEIGHBOR_WAVE_ANGLE_STEP
	var previous_angle := angle - NEIGHBOR_WAVE_ANGLE_STEP
	var current_goal := Vector3(cos(angle), 0.0, sin(angle)) * NEIGHBOR_WAVE_TARGET_RADIUS
	var previous_goal := Vector3(cos(previous_angle), 0.0, sin(previous_angle)) * NEIGHBOR_WAVE_TARGET_RADIUS
	var tangent := previous_goal - current_goal
	if tangent.length_squared() < 0.0001:
		return _segment_tangent(index)
	return tangent.normalized()


func _select_magnetic_segment() -> bool:
	var first_candidate := 1
	var end_candidate := _bones.size()

	var candidates: Array[int] = []
	for index in range(first_candidate, end_candidate):
		if not _magnetized_segments.has(index):
			candidates.append(index)
	if candidates.is_empty():
		return false

	var selected_index := candidates[_random.randi_range(0, candidates.size() - 1)]
	_magnetize_segment(selected_index)
	return true


func _magnetize_segment(index: int) -> void:
	if index <= 0 or index >= _bones.size() or _magnetized_segments.has(index):
		return
	_magnetized_segments.append(index)
	if arrival_behavior == 2:
		var angle := _magnetic_wave_start_angle + float(index - _magnetic_wave_center_index) * NEIGHBOR_WAVE_ANGLE_STEP
		_magnetic_offsets[index] = Vector3(
			cos(angle) * NEIGHBOR_WAVE_TARGET_RADIUS,
			_neighbor_wave_height_offset(index),
			sin(angle) * NEIGHBOR_WAVE_TARGET_RADIUS
		)
	else:
		_magnetic_offsets[index] = Vector3(
			_random.randf_range(-magnetic_target_spread, magnetic_target_spread),
			_random.randf_range(0.05, magnetic_target_height),
			_random.randf_range(-magnetic_target_spread, magnetic_target_spread)
		)


func _neighbor_wave_height_offset(index: int) -> float:
	var player_height := 0.7
	var center_offset := 0.0
	var collision_shape := _target.get_node_or_null("CollisionShape3D") as CollisionShape3D
	if collision_shape != null and collision_shape.shape != null:
		center_offset = collision_shape.global_position.y - _target.global_position.y
		if collision_shape.shape is SphereShape3D:
			player_height = (collision_shape.shape as SphereShape3D).radius * 2.0
		elif collision_shape.shape is CapsuleShape3D:
			player_height = (collision_shape.shape as CapsuleShape3D).height
		elif collision_shape.shape is CylinderShape3D:
			player_height = (collision_shape.shape as CylinderShape3D).height
		elif collision_shape.shape is BoxShape3D:
			player_height = (collision_shape.shape as BoxShape3D).size.y
		player_height *= collision_shape.global_transform.basis.y.length()

	var half_height := maxf((player_height - NEIGHBOR_WAVE_VERTICAL_CLEARANCE * 2.0) * 0.5, 0.0)
	if index < _magnetic_wave_center_index:
		var steps_to_head := maxi(_magnetic_wave_center_index, 1)
		var progress_to_head := float(_magnetic_wave_center_index - index) / float(steps_to_head)
		return center_offset + half_height * progress_to_head

	var steps_to_tail := maxi(_bones.size() - 1 - _magnetic_wave_center_index, 1)
	var progress_to_tail := float(index - _magnetic_wave_center_index) / float(steps_to_tail)
	return center_offset - half_height * progress_to_tail


func _apply_magnetic_pull(index: int, bone: PhysicalBone3D) -> void:
	if not _magnetic_offsets.has(index):
		return
	var goal: Vector3 = _target.global_position + _magnetic_offsets[index]
	var to_goal := goal - bone.global_position
	var desired_speed := minf(magnetic_max_speed, to_goal.length() * magnetic_attraction)
	var desired_velocity := Vector3.ZERO
	if to_goal.length_squared() > 0.0001:
		desired_velocity = to_goal.normalized() * desired_speed
	var acceleration := (desired_velocity - bone.linear_velocity) * magnetic_damping
	acceleration = acceleration.limit_length(magnetic_max_acceleration)
	var behavior_pull_multiplier := 1.0
	if arrival_behavior == 2:
		behavior_pull_multiplier = NEIGHBOR_WAVE_PULL_MULTIPLIER
		if index != _magnetic_wave_center_index:
			behavior_pull_multiplier = NEIGHBOR_WAVE_FOLLOW_PULL_MULTIPLIER
	PhysicsServer3D.body_apply_central_force(
		bone.get_rid(),
		acceleration * pile_pull_strength * behavior_pull_multiplier * bone.mass
	)


func _segment_tangent(index: int) -> Vector3:
	if index == 0:
		return _last_heading

	var toward_head := _bones[index - 1].global_position - _bones[index].global_position
	toward_head.y = 0.0
	if toward_head.length_squared() < 0.0001:
		return _last_heading
	return toward_head.normalized()


func _apply_segment_drive(index: int, bone: PhysicalBone3D, forward_guide: Vector3, phase: float, drive_amount: float) -> void:
	if drive_amount <= 0.001:
		return

	var axis := bone.global_transform.basis.y
	var collision_shape := _collision_shapes[index]
	if collision_shape != null:
		axis = collision_shape.global_transform.basis.y
	if axis.length_squared() < 0.0001:
		return
	axis = axis.normalized()
	if axis.dot(forward_guide) < 0.0:
		axis = -axis

	var tail_fraction := float(index) / float(maxi(_bones.size() - 1, 1))
	var tail_scale := lerpf(1.0, tail_drive_multiplier, tail_fraction)
	var wave_scale := 1.0 + thrust_wave_amount * sin(phase)
	var force := axis * bone.mass * segment_acceleration * speed_multiplier * tail_scale * wave_scale * drive_amount
	PhysicsServer3D.body_apply_central_force(bone.get_rid(), force)


func _apply_axis_alignment(index: int, bone: PhysicalBone3D, desired_axis: Vector3) -> void:
	var current_axis := bone.global_transform.basis.y
	var collision_shape := _collision_shapes[index]
	if collision_shape != null:
		current_axis = collision_shape.global_transform.basis.y
	if current_axis.length_squared() < 0.0001:
		return
	current_axis = current_axis.normalized()
	# Remove angular velocity around the segment's long axis: this is roll.
	var roll_spin := bone.angular_velocity.dot(current_axis)
	bone.angular_velocity -= current_axis * roll_spin
	if current_axis.dot(desired_axis) < 0.0:
		desired_axis = -desired_axis

	var perpendicular_spin := bone.angular_velocity - current_axis * bone.angular_velocity.dot(current_axis)
	var torque := current_axis.cross(desired_axis) * alignment_strength - perpendicular_spin * alignment_damping
	var dorsal_axis := bone.global_transform.basis.x
	if collision_shape != null:
		dorsal_axis = collision_shape.global_transform.basis.z
	dorsal_axis -= current_axis * dorsal_axis.dot(current_axis)
	var upright_axis := Vector3.UP - current_axis * Vector3.UP.dot(current_axis)
	if dorsal_axis.length_squared() > 0.0001 and upright_axis.length_squared() > 0.0001:
		dorsal_axis = dorsal_axis.normalized()
		upright_axis = upright_axis.normalized()
		var roll_error := atan2(current_axis.dot(dorsal_axis.cross(upright_axis)), clampf(dorsal_axis.dot(upright_axis), -1.0, 1.0))
		var roll_speed := bone.angular_velocity.dot(current_axis)
		torque += current_axis * (roll_error * roll_strength - roll_speed * roll_damping)
	if _is_piling and arrival_behavior == 2 and _magnetic_offsets.has(index):
		var neighbor_dorsal := _get_neighbor_wave_dorsal(index, current_axis)
		if neighbor_dorsal.length_squared() > 0.0001:
			var neighbor_roll_error := atan2(
				current_axis.dot(dorsal_axis.cross(neighbor_dorsal)),
				clampf(dorsal_axis.dot(neighbor_dorsal), -1.0, 1.0)
			)
			torque += current_axis * neighbor_roll_error * NEIGHBOR_WAVE_ROLL_ALIGNMENT_STRENGTH
	var active_torque_limit := alignment_torque_limit
	if _is_piling and arrival_behavior == 2 and _magnetic_offsets.has(index):
		active_torque_limit *= NEIGHBOR_WAVE_ALIGNMENT_MULTIPLIER
	torque = torque.limit_length(active_torque_limit)
	PhysicsServer3D.body_apply_torque(bone.get_rid(), torque)


func _get_neighbor_wave_dorsal(index: int, current_axis: Vector3) -> Vector3:
	var reference := Vector3.ZERO
	var neighbor_indices: Array[int] = [index - 1, index + 1]
	for neighbor_index in neighbor_indices:
		if neighbor_index <= 0 or neighbor_index >= _bones.size() or not _magnetic_offsets.has(neighbor_index):
			continue
		var neighbor_bone := _bones[neighbor_index]
		var neighbor_shape := _collision_shapes[neighbor_index]
		var neighbor_dorsal := neighbor_bone.global_transform.basis.x
		if neighbor_shape != null:
			neighbor_dorsal = neighbor_shape.global_transform.basis.z
		neighbor_dorsal -= current_axis * neighbor_dorsal.dot(current_axis)
		if neighbor_dorsal.length_squared() > 0.0001:
			reference += neighbor_dorsal.normalized()
	if reference.length_squared() < 0.0001:
		return Vector3.ZERO
	return reference.normalized()
